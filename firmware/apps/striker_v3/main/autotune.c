/*
 * Striker v3 - T_autotune (P5b, D38). Ver autotune.h.
 */
#include "autotune.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "mensajes.h"
#include "primitivas.h"
#include "supervisor.h"
#include "tareas.h"

#define ESPERA_CONEXION_MS 5000
#define ESPERA_ENVIO_MS 3000
#define ESPERA_RESPUESTA_MS 30000 /* como telemetry_receive_pid del banco */
#define ESPERA_CIERRE_MS 5000      /* a que el servidor procese lo que queda */
#define BYTES_LOTE (AT_LOTE_MAX * AT_MUESTRA)

enum { ORDEN_CONECTAR = 0, ORDEN_FIN_CORRIDA, ORDEN_CERRAR };

typedef struct {
    uint8_t tipo;
    uint8_t solo_datos;
    uint16_t puerto;
    uint32_t sesion;
    uint32_t ip;
} orden_at_t;

static StaticQueue_t s_cola_control;
static uint8_t s_cola_datos[4 * sizeof(orden_at_t)];
static QueueHandle_t s_cola;

static volatile bool s_cortar;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static at_estado_t s_estado;          /* lo escribe T_autotune; se copia con s_mux */
static at_respuesta_t s_resultado;    /* idem */
static uint32_t s_resultado_sesion;

/* Lote en armado: cabecera de 8 B, cuenta y secuencia, y las muestras, que
 * entran directo desde sb_autotune. */
static uint8_t s_lote[AT_CABECERA + 4 + BYTES_LOTE];
static size_t s_bytes; /* bytes de muestras en s_lote */
static uint16_t s_secuencia;
static int s_sock = -1;
static uint32_t s_sesion;
static bool s_solo_datos;

static void avisar(uint8_t ev, uint32_t sesion, int16_t valor)
{
    comando_t c = {
        .tipo = (uint8_t)CMD_AUTOTUNE_EVENTO,
        .origen = ORIGEN_AUTOTUNE,
        .arg = ev,
        .seq = sesion,
        .valor = valor,
    };
    /* La cola de T_supervisor tiene lugar de sobra; si estuviera llena, se
     * reintenta: un aviso perdido dejaria la sesion colgada. */
    while (!supervisor_enviar(&c)) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void cerrar_socket(void)
{
    at_cerrar(s_sock);
    s_sock = -1;
    taskENTER_CRITICAL(&s_mux);
    s_estado.conectado = false;
    taskEXIT_CRITICAL(&s_mux);
}

/* Al terminar bien: el servidor procesa todo antes de que se cierre. */
static void cerrar_ordenado(void)
{
    at_cerrar_ordenado(s_sock, ESPERA_CIERRE_MS);
    s_sock = -1;
    taskENTER_CRITICAL(&s_mux);
    s_estado.conectado = false;
    taskEXIT_CRITICAL(&s_mux);
}

/* Manda las muestras que hay en s_lote (si hay) como un lote. */
static bool mandar_lote(void)
{
    const uint16_t n = (uint16_t)(s_bytes / AT_MUESTRA);
    if (n == 0) {
        return true;
    }
    /* Las muestras ya estan en su lugar: se arma la cabecera alrededor. */
    uint8_t *contenido = s_lote + AT_CABECERA;
    const uint16_t largo = (uint16_t)(4u + (uint32_t)n * AT_MUESTRA);
    memcpy(&contenido[0], &n, 2);
    memcpy(&contenido[2], &s_secuencia, 2);
    const uint32_t crc = at_crc32(contenido, largo);
    s_lote[0] = AT_DATA_BATCH;
    s_lote[1] = AT_VERSION;
    memcpy(&s_lote[2], &largo, 2);
    memcpy(&s_lote[4], &crc, 4);
    s_secuencia++;
    s_bytes = 0;
    if (!at_enviar(s_sock, s_lote, AT_CABECERA + (size_t)largo)) {
        return false;
    }
    if (s_solo_datos) {
        at_descartar_entrada(s_sock); /* los acuses del registrador de datos */
    }
    taskENTER_CRITICAL(&s_mux);
    s_estado.lotes++;
    s_estado.muestras += n;
    taskEXIT_CRITICAL(&s_mux);
    return true;
}

/* Saca de sb_autotune lo que haya (esperando hasta espera) y manda los lotes
 * llenos. false si fallo un envio. */
static bool vaciar(TickType_t espera)
{
    size_t k = xStreamBufferReceive(sb_autotune, s_lote + AT_CABECERA + 4 + s_bytes, BYTES_LOTE - s_bytes, espera);
    s_bytes += k;
    if (s_bytes == BYTES_LOTE) {
        return mandar_lote();
    }
    return true;
}

static void fallar(at_error_t e)
{
    taskENTER_CRITICAL(&s_mux);
    s_estado.ultimo_error = (uint8_t)e;
    taskEXIT_CRITICAL(&s_mux);
    cerrar_socket();
    avisar(AT_EV_FALLO, s_sesion, (int16_t)e);
}

static void fin_corrida(void)
{
    /* T_ctrl ya no escribe: se vacia todo lo que quedo. */
    while (xStreamBufferBytesAvailable(sb_autotune) > 0) {
        if (!vaciar(0)) {
            fallar(AT_ERR_ENVIO);
            return;
        }
    }
    s_bytes -= s_bytes % AT_MUESTRA; /* no deberia pasar: T_ctrl pone muestras enteras */
    if (!mandar_lote()) {
        fallar(AT_ERR_ENVIO);
        return;
    }
    if (s_solo_datos) {
        cerrar_ordenado();
        avisar(AT_EV_DATOS_LISTOS, s_sesion, 0);
        return;
    }
    uint8_t pedido[AT_CABECERA];
    at_armar_pedido(pedido);
    if (!at_enviar(s_sock, pedido, sizeof(pedido))) {
        fallar(AT_ERR_ENVIO);
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    s_estado.pedidos++;
    taskEXIT_CRITICAL(&s_mux);
    at_respuesta_t r;
    const int e = at_recibir_respuesta(s_sock, &r, ESPERA_RESPUESTA_MS, &s_cortar);
    if (e == -3) {
        return; /* se corto: lo cierra ORDEN_CERRAR */
    }
    if (e != 0) {
        fallar(e == -2 ? AT_ERR_PLAZO : AT_ERR_RESPUESTA);
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    s_resultado = r;
    s_resultado_sesion = s_sesion;
    taskEXIT_CRITICAL(&s_mux);
    if (r.convergio) {
        cerrar_ordenado(); /* ultima respuesta: la sesion termina */
    }
    avisar(AT_EV_GANANCIAS, s_sesion, 0);
}

static void atender(const orden_at_t *o)
{
    switch (o->tipo) {
    case ORDEN_CONECTAR:
        cerrar_socket();
        xStreamBufferReset(sb_autotune); /* nadie espera en el: T_ctrl escribe sin esperar */
        s_bytes = 0;
        s_secuencia = 0;
        s_sesion = o->sesion;
        s_solo_datos = o->solo_datos != 0;
        taskENTER_CRITICAL(&s_mux);
        memset(&s_estado, 0, sizeof(s_estado));
        s_estado.sesion = o->sesion;
        taskEXIT_CRITICAL(&s_mux);
        s_sock = at_conectar(o->ip, o->puerto, ESPERA_CONEXION_MS, ESPERA_ENVIO_MS);
        if (s_sock < 0) {
            avisar(AT_EV_NO_CONECTO, o->sesion, 0);
            return;
        }
        taskENTER_CRITICAL(&s_mux);
        s_estado.conectado = true;
        taskEXIT_CRITICAL(&s_mux);
        avisar(AT_EV_CONECTADO, o->sesion, 0);
        break;
    case ORDEN_FIN_CORRIDA:
        if (s_sock >= 0 && o->sesion == s_sesion) {
            fin_corrida();
        }
        break;
    case ORDEN_CERRAR:
    default:
        cerrar_socket();
        s_bytes = 0;
        s_cortar = false;
        break;
    }
}

static QueueHandle_t cola(void)
{
    if (s_cola == NULL) {
        s_cola = xQueueCreateStatic(4, sizeof(orden_at_t), s_cola_datos, &s_cola_control);
    }
    return s_cola;
}

static void ordenar(const orden_at_t *o)
{
    /* 4 lugares: T_supervisor manda una orden y espera su aviso. */
    (void)xQueueSend(cola(), o, pdMS_TO_TICKS(50));
}

void autotune_conectar(uint32_t sesion, uint32_t ip, uint16_t puerto, bool solo_datos)
{
    orden_at_t o = {.tipo = ORDEN_CONECTAR, .solo_datos = solo_datos, .puerto = puerto, .sesion = sesion, .ip = ip};
    s_cortar = false;
    ordenar(&o);
}

void autotune_fin_corrida(uint32_t sesion)
{
    orden_at_t o = {.tipo = ORDEN_FIN_CORRIDA, .sesion = sesion};
    ordenar(&o);
}

void autotune_cerrar(void)
{
    orden_at_t o = {.tipo = ORDEN_CERRAR};
    s_cortar = true; /* corta la espera de la respuesta, si la hay */
    ordenar(&o);
}

bool autotune_resultado(uint32_t sesion, at_respuesta_t *r)
{
    taskENTER_CRITICAL(&s_mux);
    const bool ok = s_resultado_sesion == sesion;
    *r = s_resultado;
    taskEXIT_CRITICAL(&s_mux);
    return ok;
}

void autotune_estado(at_estado_t *e)
{
    taskENTER_CRITICAL(&s_mux);
    *e = s_estado;
    taskEXIT_CRITICAL(&s_mux);
}

const char *autotune_texto_error(uint8_t e)
{
    switch (e) {
    case AT_ERR_NINGUNO:
        return "ninguno";
    case AT_ERR_ENVIO:
        return "no se pudo enviar (servidor caido o red)";
    case AT_ERR_RESPUESTA:
        return "respuesta mala o el servidor cerro la conexion";
    case AT_ERR_PLAZO:
        return "el servidor no respondio en 30 s";
    default:
        return "?";
    }
}

void autotune_tarea(void *arg)
{
    tarea_info_t *t = (tarea_info_t *)arg;
    (void)t;
    QueueHandle_t q = cola();
    xEventGroupWaitBits(eg_system, EG_INICIO_LISTO, pdFALSE, pdTRUE, portMAX_DELAY);
    for (;;) {
        orden_at_t o;
        /* Conectado: revisa las ordenes sin esperar y vacia sb_autotune cada
         * 20 ms (se despierta antes con 100 muestras). Si no, solo espera. */
        if (xQueueReceive(q, &o, s_sock >= 0 ? 0 : portMAX_DELAY) == pdTRUE) {
            atender(&o);
            continue;
        }
        if (s_sock >= 0 && !vaciar(pdMS_TO_TICKS(20))) {
            fallar(AT_ERR_ENVIO);
        }
    }
}
