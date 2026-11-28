/*
 * Striker v3 - T_supervisor (Core 0, prioridad 19).
 *
 * Despierta cada 20 ms, cuando llega un comando a q_cmd o con un aviso de
 * T_ctrl, y tambien justo cuando vence el plazo del enlace: asi detecta la
 * perdida del latido con 1 ms de resolucion y no con los 20 ms del ciclo.
 *
 * Toda transicion la decide striker::next() (modos.h). En P3b ningun modo
 * mueve nada: no hay pines de motor configurados. Los modos Teleop, Ruta,
 * Autotune y Calibracion solo existen como estados.
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "medicion.h"
#include "primitivas.h"
#include "red.h"
#include "supervisor.h"
#include "tareas.h"

#define CONTEO_US 10000000 /* comando "conteo": una linea cada 10 s */

static TaskHandle_t s_tarea;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED; /* protege s_publico */

/* Estado propio de T_supervisor: solo esta tarea lo toca. */
static modo_t s_modo = MODO_BOOT;
static falla_t s_falla = FALLA_NINGUNA;
static bool s_sim_sensores;
static bool s_sim_estimador;
static bool s_hay_latido;       /* llego al menos un latido */
static bool s_latido_al_dia;    /* el ultimo latido tiene menos de 300 ms */
static int64_t s_t_latido_us;   /* llegada del ultimo latido (la marca T_net) */
static uint32_t s_seq_latido;
static uint32_t s_seq_orden;
static uint32_t s_transiciones;
static uint32_t s_enlaces_perdidos;
static uint32_t s_retraso_min_us;
static uint32_t s_retraso_max_us;
static uint32_t s_retraso_ultimo_us;

static sup_estado_t s_publico; /* copia para la consola (s_mux) */
static parametros_t s_params;  /* ParamStore en RAM (mx_params) */

/* ---------------------------------------------------------------------- */

static void sup_log(int64_t ahora, const char *fmt, ...)
{
    va_list args;
    printf("[%9.3f] ", (double)ahora / 1e6);
    va_start(args, fmt);
    vprintf(fmt, args);
    va_end(args);
    printf("\n");
}

const char *supervisor_nombre_falla(falla_t f)
{
    switch (f) {
    case FALLA_NINGUNA:
        return "";
    case FALLA_ARRANQUE:
        return "arranque";
    case FALLA_SENSORES:
        return "sensores";
    case FALLA_DESBORDE:
        return "desborde_ctrl";
    case FALLA_ULP:
        return "ulp";
    case FALLA_BATERIA:
        return "bateria";
    }
    return "?";
}

static bool latido_vigente(int64_t ahora)
{
    return s_hay_latido && (ahora - s_t_latido_us) < PLAZO_ENLACE_US;
}

/* La causa de la falla ya no esta? */
static bool falla_resuelta(void)
{
    switch (s_falla) {
    case FALLA_SENSORES:
        return s_sim_sensores;
    case FALLA_DESBORDE:
        return true; /* pasajera: basta con que el operador rearme */
    case FALLA_ARRANQUE:
        return false; /* hay que reiniciar la placa */
    default:
        return true;
    }
}

static guardas_t guardas(int64_t ahora)
{
    guardas_t g = {
        .bateria_ok = true,              /* E2: no hay medicion de bateria (D18) */
        .sensores_ok = s_sim_sensores,   /* P3b: no hay sensores; se simulan */
        .enlace_ok = latido_vigente(ahora),
        .estimador_listo = s_sim_estimador,
        .falla_resuelta = falla_resuelta(),
    };
    return g;
}

static void publicar_estado(int64_t ahora)
{
    sup_estado_t e = {
        .modo = s_modo,
        .falla = s_falla,
        .guardas = guardas(ahora),
        .hay_latido = s_hay_latido,
        .seq_latido = s_seq_latido,
        .t_latido_us = s_t_latido_us,
        .enlaces_perdidos = s_enlaces_perdidos,
        .retraso_min_us = s_retraso_min_us,
        .retraso_max_us = s_retraso_max_us,
        .retraso_ultimo_us = s_retraso_ultimo_us,
        .transiciones = s_transiciones,
    };
    taskENTER_CRITICAL(&s_mux);
    s_publico = e;
    taskEXIT_CRITICAL(&s_mux);
}

static void guardar_params(void)
{
    parametros_t p = {
        .sim_sensores = s_sim_sensores,
        .sim_estimador = s_sim_estimador,
        .latido_ms = LATIDO_ESPERADO_MS,
        .plazo_enlace_ms = PLAZO_ENLACE_US / 1000,
        .periodo_sup_ms = PERIODO_SUP_MS,
    };
    if (xSemaphoreTake(mx_params, pdMS_TO_TICKS(20)) == pdTRUE) {
        s_params = p;
        xSemaphoreGive(mx_params);
    }
}

/* Cambia el modo y lo publica. Orden de los bits pensado para la seguridad:
 * ARMADO se apaga antes que el bit del modo viejo y se prende al final. */
static void cambiar_modo(modo_t nuevo, int64_t ahora)
{
    if (!modos_armado(nuevo)) {
        xEventGroupClearBits(eg_mode, EG_ARMADO);
        /* P4a: aqui se ordena la parada de los ESC al salir de un modo armado. */
    }
    xEventGroupClearBits(eg_mode, EG_MODOS_TODOS & ~EG_MODO(nuevo));
    xEventGroupSetBits(eg_mode, EG_MODO(nuevo));
    if (modos_armado(nuevo)) {
        xEventGroupSetBits(eg_mode, EG_ARMADO);
    }
    if (nuevo != s_modo) {
        s_transiciones++;
    }
    s_modo = nuevo;

    orden_ctrl_t o = {
        .modo = (uint8_t)nuevo,
        .falla = (uint8_t)s_falla,
        .seq = ++s_seq_orden,
        .t_us = ahora,
    };
    xQueueOverwrite(mb_ctrl_cmd, &o);
}

/* Evalua un evento con las guardas de este instante. Devuelve el modo final. */
static modo_t aplicar(evento_t ev, falla_t causa, int64_t ahora)
{
    guardas_t g = guardas(ahora);
    modo_t antes = s_modo;
    modo_t despues = modos_siguiente(antes, ev, &g);
    if (despues != antes) {
        if (despues == MODO_FALLA) {
            s_falla = causa;
        } else if (antes == MODO_FALLA) {
            s_falla = FALLA_NINGUNA;
        }
        cambiar_modo(despues, ahora);
    }
    return despues;
}

static void responder(const comando_t *c, bool ok, const char *err)
{
    if (c->origen == ORIGEN_RED) {
        red_responder(c, ok, err);
    }
}

/* Una orden que pide un modo (o parar o rearmar). Escribe una linea con el
 * resultado y responde a la PC si la orden vino por la red. */
static void ordenar(const comando_t *c, evento_t ev, modo_t esperado, bool basta_desarmar, const char *pedido,
                    int64_t ahora)
{
    const char *quien = (c->origen == ORIGEN_RED) ? "PC" : "consola";
    guardas_t g = guardas(ahora);
    modo_t antes = s_modo;
    const char *motivo = modos_motivo(antes, ev, &g);
    modo_t despues = aplicar(ev, FALLA_NINGUNA, ahora);
    bool ok = basta_desarmar ? !modos_armado(despues) : (despues == esperado);

    if (despues != antes) {
        sup_log(ahora, "%s pide %s: %s -> %s", quien, pedido, modos_nombre(antes), modos_nombre(despues));
    } else if (ok) {
        sup_log(ahora, "%s pide %s: sigue en %s", quien, pedido, modos_nombre(despues));
    } else {
        sup_log(ahora, "%s pide %s: rechazado (%s); sigue en %s", quien, pedido, motivo ? motivo : "no permitido",
                modos_nombre(despues));
    }
    responder(c, ok, ok ? "" : (motivo ? motivo : "no permitido"));
}

static void simular(const comando_t *c, int64_t ahora)
{
    switch ((sim_t)c->arg) {
    case SIM_SENSORES_ON:
        s_sim_sensores = true;
        sup_log(ahora, "simulacion: sensores listos (solo P3b; no hay motores configurados)");
        break;
    case SIM_SENSORES_OFF:
        s_sim_sensores = false;
        sup_log(ahora, "simulacion: sensores no listos");
        break;
    case SIM_SENSORES_FALLA: {
        s_sim_sensores = false;
        modo_t antes = s_modo;
        modo_t despues = aplicar(EV_FALLA_SENSORES, FALLA_SENSORES, ahora);
        sup_log(ahora, "simulacion: falla de sensores; %s -> %s", modos_nombre(antes), modos_nombre(despues));
        break;
    }
    case SIM_ESTIMADOR_ON:
        s_sim_estimador = true;
        sup_log(ahora, "simulacion: estimador listo");
        break;
    case SIM_ESTIMADOR_OFF:
        s_sim_estimador = false;
        sup_log(ahora, "simulacion: estimador no listo");
        break;
    }
    guardar_params();
}

static void procesar(const comando_t *c, int64_t ahora)
{
    switch ((tipo_cmd_t)c->tipo) {
    case CMD_LATIDO:
        if (!s_latido_al_dia) {
            sup_log(ahora, "enlace con la PC %s (seq %lu)", s_hay_latido ? "recuperado" : "establecido",
                    (unsigned long)c->seq);
        }
        s_hay_latido = true;
        s_latido_al_dia = true;
        s_t_latido_us = c->t_us;
        s_seq_latido = c->seq;
        break;
    case CMD_MODO: {
        modo_t pedido = (modo_t)c->arg;
        evento_t ev = modos_evento_para(pedido);
        if (ev == NUM_EVENTOS) {
            responder(c, false, "modo no valido");
            break;
        }
        ordenar(c, ev, pedido, false, modos_nombre(pedido), ahora);
        break;
    }
    case CMD_PARAR:
        ordenar(c, EV_CMD_PARAR, MODO_IDLE, true, "parar", ahora);
        break;
    case CMD_REARMAR:
        ordenar(c, EV_CMD_REARMAR, MODO_IDLE, false, "rearmar", ahora);
        break;
    case CMD_SIMULAR:
        if (c->origen == ORIGEN_CONSOLA) { /* nunca desde la red */
            simular(c, ahora);
        }
        break;
    case CMD_REINICIAR_ENLACE:
        s_enlaces_perdidos = 0;
        s_retraso_min_us = 0;
        s_retraso_max_us = 0;
        s_retraso_ultimo_us = 0;
        break;
    }
}

/* Vencio el plazo del latido? Se revisa en cada vuelta del lazo. */
static void revisar_enlace(int64_t ahora)
{
    if (!s_latido_al_dia || (ahora - s_t_latido_us) < PLAZO_ENLACE_US) {
        return;
    }
    s_latido_al_dia = false;
    uint32_t retraso = (uint32_t)(ahora - s_t_latido_us);
    s_retraso_ultimo_us = retraso;
    if (s_enlaces_perdidos == 0 || retraso < s_retraso_min_us) {
        s_retraso_min_us = retraso;
    }
    if (retraso > s_retraso_max_us) {
        s_retraso_max_us = retraso;
    }
    s_enlaces_perdidos++;

    modo_t antes = s_modo;
    modo_t despues = aplicar(EV_ENLACE_PERDIDO, FALLA_NINGUNA, ahora);
    if (despues != antes) {
        sup_log(ahora, "enlace perdido: ultimo latido (seq %lu) hace %.1f ms; %s -> %s", (unsigned long)s_seq_latido,
                (double)retraso / 1000.0, modos_nombre(antes), modos_nombre(despues));
    } else {
        sup_log(ahora, "enlace perdido: ultimo latido (seq %lu) hace %.1f ms; sigue en %s",
                (unsigned long)s_seq_latido, (double)retraso / 1000.0, modos_nombre(despues));
    }
}

/* Parte periodica (cada 20 ms): por ahora, la linea del comando "conteo". */
static void trabajo_periodico(void)
{
    static int64_t proximo = 0;
    if (!g_conteo_activo) {
        proximo = 0;
        return;
    }
    int64_t ahora = esp_timer_get_time();
    if (ahora >= proximo) {
        printf("conteo %lu %lld\n", (unsigned long)g_activaciones, (long long)ahora);
        proximo = ahora + CONTEO_US;
    }
}

/* Ticks hasta el siguiente instante en que hay que revisar algo. */
static TickType_t calcular_espera(TickType_t proximo)
{
    TickType_t tick = xTaskGetTickCount();
    TickType_t espera = ((int32_t)(proximo - tick) > 0) ? (proximo - tick) : 0;
    if (s_latido_al_dia) {
        int64_t falta_us = s_t_latido_us + PLAZO_ENLACE_US - esp_timer_get_time();
        /* Redondeo hacia arriba: nunca se despierta antes del plazo sin
         * volver a revisar; a lo sumo, 1 ms despues. */
        TickType_t t_enlace = (falta_us <= 0) ? 0 : (TickType_t)((falta_us + 999) / 1000);
        if (t_enlace < espera) {
            espera = t_enlace;
        }
    }
    return espera;
}

void tarea_supervisor(void *arg)
{
    tarea_info_t *t = (tarea_info_t *)arg;
    xEventGroupWaitBits(eg_system, EG_INICIO_LISTO, pdFALSE, pdTRUE, portMAX_DELAY);

    /* Boot: revisar lo basico y pasar a Idle. Ningun pin de motor se configura. */
    int64_t ahora = esp_timer_get_time();
    cambiar_modo(MODO_BOOT, ahora);
    bool init_ok = primitivas_listas() && esp_psram_is_initialized();
    modo_t m = aplicar(init_ok ? EV_INIT_OK : EV_INIT_FALLO, FALLA_ARRANQUE, ahora);
    sup_log(ahora, "arranque %s: boot -> %s", init_ok ? "correcto" : "con errores", modos_nombre(m));
    guardar_params();
    publicar_estado(ahora);

    TickType_t proximo = xTaskGetTickCount() + pdMS_TO_TICKS(PERIODO_SUP_MS);
    for (;;) {
        uint32_t avisos = 0;
        xTaskNotifyWait(0, UINT32_MAX, &avisos, calcular_espera(proximo));
        uint32_t c0 = esp_cpu_get_cycle_count();
        ahora = esp_timer_get_time();

        comando_t c;
        while (xQueueReceive(q_cmd, &c, 0) == pdTRUE) {
            procesar(&c, ahora);
        }
        if (avisos & AVISO_DESBORDE) {
            modo_t antes = s_modo;
            modo_t despues = aplicar(EV_DESBORDE_CTRL, FALLA_DESBORDE, ahora);
            sup_log(ahora, "T_ctrl perdio 3 o mas activaciones seguidas con los motores armados: %s -> %s",
                    modos_nombre(antes), modos_nombre(despues));
        }
        revisar_enlace(esp_timer_get_time());

        if ((int32_t)(xTaskGetTickCount() - proximo) >= 0) {
            trabajo_periodico();
            uint32_t c1 = esp_cpu_get_cycle_count();
            int64_t liberacion = tareas_origen_us() + (int64_t)proximo * portTICK_PERIOD_MS * 1000;
            int64_t respuesta = esp_timer_get_time() - liberacion;
            med_registrar(&t->ejec, c1 - c0);
            med_registrar(&t->resp, (respuesta > 0) ? (uint32_t)respuesta : 0);
            proximo += pdMS_TO_TICKS(PERIODO_SUP_MS);
            if ((int32_t)(xTaskGetTickCount() - proximo) >= 0) {
                proximo = xTaskGetTickCount() + pdMS_TO_TICKS(PERIODO_SUP_MS); /* se atraso: sin rafagas */
            }
        }
        publicar_estado(esp_timer_get_time());
    }
}

void supervisor_usar_tarea(TaskHandle_t tarea)
{
    s_tarea = tarea;
}

bool supervisor_enviar(const comando_t *c)
{
    if (xQueueSend(q_cmd, c, 0) != pdTRUE) {
        return false;
    }
    if (s_tarea != NULL) {
        xTaskNotify(s_tarea, AVISO_COMANDO, eSetBits);
    }
    return true;
}

void IRAM_ATTR supervisor_avisar_desborde(void)
{
    if (s_tarea != NULL) {
        xTaskNotify(s_tarea, AVISO_DESBORDE, eSetBits);
    }
}

void supervisor_estado(sup_estado_t *e)
{
    taskENTER_CRITICAL(&s_mux);
    *e = s_publico;
    taskEXIT_CRITICAL(&s_mux);
}

bool supervisor_params(parametros_t *p)
{
    if (xSemaphoreTake(mx_params, pdMS_TO_TICKS(20)) != pdTRUE) {
        return false;
    }
    *p = s_params;
    xSemaphoreGive(mx_params);
    return true;
}
