/*
 * Striker v3 - red (Core 0).
 *
 *   T_net (prioridad 15): arranca el WiFi en modo estacion, sin ahorro de
 *     energia, y escucha UDP en el puerto 12345. Valida cada datagrama y pasa
 *     latidos y ordenes (P6a: tambien vel, ruta y autotune) a T_supervisor por
 *     la cola q_cmd. No decide nada.
 *   T_telemetry (prioridad 12): recibe las tramas de T_nav por el message
 *     buffer mbuf_telemetry y las envia a la PC (puerto 12346), a 50 Hz.
 *
 * Los contadores los escriben T_net, T_telemetry, T_supervisor (acks) y el
 * manejador de eventos del WiFi, todos en el Core 0, protegidos por un
 * spinlock corto. La red y la clave nunca se imprimen.
 */
#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "esp_cpu.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "sdkconfig.h"

#include "medicion.h"
#include "modos.h"
#include "nav.h"
#include "primitivas.h"
#include "protocolo.h"
#include "red.h"
#include "supervisor.h"
#include "tareas.h"

#define AVISO_RED_CONECTADA    (1u << 0)
#define AVISO_RED_DESCONECTADA (1u << 1)

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED; /* protege s_red y s_avisos */
static estado_red_t s_red;
static uint32_t s_avisos; /* lo que T_net debe imprimir (el manejador de eventos no imprime) */
static int s_sock = -1;   /* puerto de ordenes: lo lee T_net; T_supervisor responde por el */
static int s_sock_tel = -1;

/* Ruta por puntos (P6a): la escribe T_net y la lee T_supervisor, con s_mux. */
static float s_puntos[PROTO_MAX_PUNTOS][4];
static int s_num_puntos;
static uint32_t s_ver_puntos;

/* ---------------------------------------------------------------------- */

void red_ip_texto(uint32_t ip, char *buf, int cap)
{
    snprintf(buf, (size_t)cap, "%u.%u.%u.%u", (unsigned)(ip & 0xFF), (unsigned)((ip >> 8) & 0xFF),
             (unsigned)((ip >> 16) & 0xFF), (unsigned)((ip >> 24) & 0xFF));
}

static const char *explicar_motivo(unsigned motivo)
{
    switch (motivo) {
    case WIFI_REASON_NO_AP_FOUND:
    case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
        return "no encuentra la red: revise el nombre y que sea de 2,4 GHz";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
        return "la seguridad de la red no coincide: use WPA2 (o deje la clave vacia si la red es abierta)";
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_AUTH_EXPIRE:
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
        return "fallo la autenticacion: revise la clave";
    case WIFI_REASON_BEACON_TIMEOUT:
        return "se perdio la senal de la red";
    case WIFI_REASON_ASSOC_LEAVE:
        return "la placa salio de la red";
    default:
        return "ver wifi_err_reason_t en la documentacion de ESP-IDF";
    }
}

/* Manejador de eventos del WiFi (tarea de eventos del sistema, Core 0). Su
 * pila es pequena: no imprime; deja el aviso para T_net. */
static void al_evento(void *arg, esp_event_base_t base, int32_t id, void *datos)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = (const wifi_event_sta_disconnected_t *)datos;
        xEventGroupClearBits(eg_system, EG_WIFI_ARRIBA);
        taskENTER_CRITICAL(&s_mux);
        bool estaba = s_red.conectada;
        s_red.conectada = false;
        s_red.desconexiones++;
        s_red.ultimo_motivo = d->reason;
        if (estaba || s_red.desconexiones == 1 || (s_red.desconexiones % 10) == 0) {
            s_avisos |= AVISO_RED_DESCONECTADA; /* no llenar la consola con cada reintento */
        }
        taskEXIT_CRITICAL(&s_mux);
        esp_wifi_connect(); /* reintentar; cada intento tarda lo que dura el escaneo */
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)datos;
        taskENTER_CRITICAL(&s_mux);
        s_red.conectada = true;
        s_red.ip_placa = e->ip_info.ip.addr;
        s_red.conexiones++;
        s_avisos |= AVISO_RED_CONECTADA;
        taskEXIT_CRITICAL(&s_mux);
        xEventGroupSetBits(eg_system, EG_WIFI_ARRIBA);
    }
}

/* Arranca el WiFi en modo estacion. false si no hay red configurada o falla. */
static bool wifi_iniciar(void)
{
    const char *ssid = CONFIG_STRIKER_WIFI_SSID;
    const char *clave = CONFIG_STRIKER_WIFI_CLAVE;
    size_t largo_ssid = strlen(ssid);
    size_t largo_clave = strlen(clave);
    wifi_config_t wc;

    if (largo_ssid == 0) {
        printf("WiFi sin configurar: ponga la red con 'idf.py menuconfig' -> 'Striker v3: red WiFi'.\n");
        return false;
    }
    if (largo_ssid > sizeof(wc.sta.ssid) || largo_clave > sizeof(wc.sta.password) ||
        (largo_clave > 0 && largo_clave < 8)) {
        printf("WiFi: el nombre de la red admite hasta 32 caracteres y la clave, de 8 a 64 (o vacia si la red es "
               "abierta). Revise menuconfig.\n");
        return false;
    }

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err == ESP_OK) {
        err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, al_evento, NULL, NULL);
    }
    if (err == ESP_OK) {
        err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, al_evento, NULL, NULL);
    }
    if (err == ESP_OK) {
        err = esp_wifi_set_storage(WIFI_STORAGE_RAM); /* la red y la clave no se guardan en la flash */
    }
    if (err == ESP_OK) {
        memset(&wc, 0, sizeof(wc));
        memcpy(wc.sta.ssid, ssid, largo_ssid);
        memcpy(wc.sta.password, clave, largo_clave);
        wc.sta.threshold.authmode = (largo_clave == 0) ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
        err = esp_wifi_set_mode(WIFI_MODE_STA);
    }
    if (err == ESP_OK) {
        err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err == ESP_OK) {
        /* Sin ahorro de energia: con el ahorro activo, la latencia sube a 100 ms o mas. */
        err = esp_wifi_set_ps(WIFI_PS_NONE);
    }
    if (err != ESP_OK) {
        printf("WiFi: no arranco (%s).\n", esp_err_to_name(err));
        return false;
    }
    printf("WiFi: conectando a la red de menuconfig (sin ahorro de energia)...\n");
    return true;
}

static void imprimir_avisos(void)
{
    taskENTER_CRITICAL(&s_mux);
    uint32_t avisos = s_avisos;
    s_avisos = 0;
    uint32_t ip = s_red.ip_placa;
    unsigned motivo = s_red.ultimo_motivo;
    taskEXIT_CRITICAL(&s_mux);

    if (avisos & AVISO_RED_DESCONECTADA) {
        printf("WiFi: sin conexion (motivo %u: %s); reintentando.\n", motivo, explicar_motivo(motivo));
    }
    if (avisos & AVISO_RED_CONECTADA) {
        char txt[16];
        int rssi = 0;
        int canal = 0;
        red_ip_texto(ip, txt, sizeof(txt));
        red_rssi(&rssi, &canal);
        printf("WiFi: conectado. IP de la placa: %s (RSSI %d dBm, canal %d). Puerto de ordenes: %d.\n", txt, rssi,
               canal, CONFIG_STRIKER_PUERTO_COMANDOS);
    }
}

static void enviar_ack(const struct sockaddr_in *dst, bool con_seq, uint32_t seq, bool ok, const char *err)
{
    char txt[128];
    int n = proto_ack(txt, sizeof(txt), con_seq, seq, ok, err);
    if (s_sock < 0 || n <= 0 || n >= (int)sizeof(txt)) {
        return;
    }
    if (sendto(s_sock, txt, (size_t)n, 0, (const struct sockaddr *)dst, sizeof(*dst)) == n) {
        taskENTER_CRITICAL(&s_mux);
        s_red.acks++;
        taskEXIT_CRITICAL(&s_mux);
    }
}

void red_responder(const comando_t *c, bool ok, const char *err)
{
    struct sockaddr_in dst = {
        .sin_family = AF_INET,
        .sin_port = htons(c->puerto),
        .sin_addr.s_addr = c->ip,
    };
    enviar_ack(&dst, c->con_seq != 0, c->seq, ok, err);
}

static void contar_latido(const mensaje_t *m, int64_t t)
{
    taskENTER_CRITICAL(&s_mux);
    s_red.latidos++;
    if (s_red.t_ultimo_latido_us != 0) {
        int64_t dt = t - s_red.t_ultimo_latido_us;
        if (dt >= PLAZO_ENLACE_US) {
            s_red.pausas++;
        } else if (dt > 0) {
            uint32_t d = (uint32_t)dt;
            if (s_red.intervalos == 0 || d < s_red.intervalo_min_us) {
                s_red.intervalo_min_us = d;
            }
            if (d > s_red.intervalo_max_us) {
                s_red.intervalo_max_us = d;
            }
            s_red.intervalo_suma_us += d;
            s_red.intervalos++;
        }
    }
    s_red.t_ultimo_latido_us = t;
    if (m->con_seq) {
        if (s_red.hay_seq) {
            if (m->seq > s_red.ultimo_seq + 1u) {
                s_red.latidos_perdidos += m->seq - s_red.ultimo_seq - 1u;
            } else if (m->seq <= s_red.ultimo_seq) {
                s_red.seq_reiniciado++;
            }
        }
        s_red.hay_seq = true;
        s_red.ultimo_seq = m->seq;
    }
    taskEXIT_CRITICAL(&s_mux);
}

bool red_puntos(uint32_t version, float pts[][4], int *n)
{
    bool ok;
    taskENTER_CRITICAL(&s_mux);
    ok = (version == s_ver_puntos);
    if (ok) {
        memcpy(pts, s_puntos, sizeof(s_puntos));
        *n = s_num_puntos;
    }
    taskEXIT_CRITICAL(&s_mux);
    return ok;
}

static uint32_t guardar_puntos(const mensaje_t *m)
{
    taskENTER_CRITICAL(&s_mux);
    memcpy(s_puntos, m->puntos, sizeof(s_puntos));
    s_num_puntos = m->num_puntos;
    uint32_t v = ++s_ver_puntos;
    taskEXIT_CRITICAL(&s_mux);
    return v;
}

static void procesar_datagrama(const char *datos, size_t largo, const struct sockaddr_in *rem, int64_t t)
{
    taskENTER_CRITICAL(&s_mux);
    s_red.datagramas++;
    uint32_t filtro = s_red.ip_filtro;
    taskEXIT_CRITICAL(&s_mux);

    if (filtro != 0 && rem->sin_addr.s_addr != filtro) {
        taskENTER_CRITICAL(&s_mux);
        s_red.rechazados_ip++;
        taskEXIT_CRITICAL(&s_mux);
        return; /* de otro equipo: ni se responde */
    }

    static mensaje_t m; /* ~420 B: fuera de la pila; solo la usa T_net */
    proto_err_t err = proto_parsear(datos, largo, &m);
    if (err != PROTO_OK) {
        taskENTER_CRITICAL(&s_mux);
        s_red.invalidos++;
        taskEXIT_CRITICAL(&s_mux);
        char txt[64];
        if (err == PROTO_ERR_CAMPO && m.campo[0] != '\0') {
            snprintf(txt, sizeof(txt), "campo no valido: %s", m.campo);
        } else {
            snprintf(txt, sizeof(txt), "%s", proto_error_texto(err));
        }
        enviar_ack(rem, m.con_seq, m.seq, false, txt);
        return;
    }

    /* Remitente valido: a el va la telemetria (si no hay filtro de IP). */
    taskENTER_CRITICAL(&s_mux);
    s_red.ip_pc = rem->sin_addr.s_addr;
    s_red.puerto_pc = ntohs(rem->sin_port);
    taskEXIT_CRITICAL(&s_mux);

    comando_t c = {
        .origen = ORIGEN_RED,
        .con_seq = m.con_seq ? 1 : 0,
        .seq = m.seq,
        .t_us = t,
        .ip = rem->sin_addr.s_addr,
        .puerto = ntohs(rem->sin_port),
    };
    switch (m.tipo) {
    case MSG_LATIDO:
        c.tipo = CMD_LATIDO;
        contar_latido(&m, t);
        break;
    case MSG_MODO: {
        modo_t pedido = MODO_IDLE;
        modos_desde_nombre(m.modo, &pedido); /* el protocolo ya valido el nombre */
        c.tipo = CMD_MODO;
        c.arg = (uint8_t)pedido;
        break;
    }
    case MSG_PARAR:
        c.tipo = CMD_PARAR;
        break;
    case MSG_REARMAR:
        c.tipo = CMD_REARMAR;
        break;
    case MSG_VEL: /* P6a: sin duracion; cada 'vel' vale 250 ms */
        c.tipo = CMD_VEL;
        c.f[0] = m.vx;
        c.f[1] = m.vy;
        c.f[2] = m.w;
        c.valor = (int16_t)m.lim;
        break;
    case MSG_RUTA:
        c.tipo = CMD_RUTA;
        c.valor = (int16_t)m.lim;
        switch (m.ruta) {
        case PROTO_RUTA_RECTA:
            c.arg = RUTA_RECTA;
            c.f[0] = m.largo_m;
            c.f[1] = m.rumbo_rad;
            c.f[2] = m.v_m_s;
            break;
        case PROTO_RUTA_CIRCULO:
        case PROTO_RUTA_OCHO:
            c.arg = (m.ruta == PROTO_RUTA_OCHO) ? RUTA_OCHO
                    : m.horario                 ? RUTA_CIRCULO_HORARIO
                                                : RUTA_CIRCULO_ANTIHORARIO;
            c.f[0] = m.radio_m;
            c.f[1] = (float)m.vueltas;
            c.f[2] = m.v_m_s;
            break;
        default: /* PROTO_RUTA_PUNTOS (el protocolo ya valido el tipo) */
            c.arg = RUTA_PUNTOS;
            c.duracion_ms = guardar_puntos(&m);
            break;
        }
        break;
    case MSG_AUTOTUNE:
        c.tipo = CMD_AUTOTUNE;
        c.ip_servidor = m.ip;
        c.f[0] = m.escala;
        c.f[1] = (float)m.lim;
        c.arg = m.solo_datos ? 1 : 0;
        c.duracion_ms = m.puerto;
        break;
    default:
        taskENTER_CRITICAL(&s_mux);
        s_red.sin_soporte++;
        taskEXIT_CRITICAL(&s_mux);
        enviar_ack(rem, m.con_seq, m.seq, false, "todavia no disponible en este firmware");
        return;
    }
    if (!supervisor_enviar(&c)) {
        taskENTER_CRITICAL(&s_mux);
        s_red.cola_llena++;
        taskEXIT_CRITICAL(&s_mux);
        if (c.tipo != CMD_LATIDO) {
            enviar_ack(rem, m.con_seq, m.seq, false, "ocupado");
        }
    }
}

static void preparar_filtro(void)
{
    const char *texto = CONFIG_STRIKER_PC_IP;
    struct in_addr a;
    uint32_t filtro = 0;
    bool invalido = false;
    if (texto[0] != '\0') {
        if (inet_aton(texto, &a) != 0) {
            filtro = a.s_addr;
        } else {
            invalido = true;
            printf("Red: la IP de la PC de menuconfig no es valida; se acepta cualquier PC.\n");
        }
    }
    taskENTER_CRITICAL(&s_mux);
    s_red.ip_filtro = filtro;
    s_red.filtro_invalido = invalido;
    taskEXIT_CRITICAL(&s_mux);
}

void tarea_net(void *arg)
{
    tarea_info_t *t = (tarea_info_t *)arg;
    static char buf[PROTO_MAX_DATAGRAMA + 1]; /* +1: para saber si llego uno mas largo */

    xEventGroupWaitBits(eg_system, EG_INICIO_LISTO, pdFALSE, pdTRUE, portMAX_DELAY);
    preparar_filtro();
    bool configurada = CONFIG_STRIKER_WIFI_SSID[0] != '\0';
    bool iniciada = wifi_iniciar();
    taskENTER_CRITICAL(&s_mux);
    s_red.configurada = configurada;
    s_red.iniciada = iniciada;
    taskEXIT_CRITICAL(&s_mux);

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_STRIKER_PUERTO_COMANDOS),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (s_sock < 0 || bind(s_sock, (struct sockaddr *)&local, sizeof(local)) != 0) {
        printf("Red: no se pudo abrir el puerto UDP %d (errno %d).\n", CONFIG_STRIKER_PUERTO_COMANDOS, errno);
        for (;;) {
            vTaskDelay(portMAX_DELAY);
        }
    }
    /* recvfrom vuelve cada 100 ms aunque no llegue nada, para imprimir los avisos del WiFi. */
    struct timeval espera = {.tv_sec = 0, .tv_usec = 100000};
    setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &espera, sizeof(espera));

    for (;;) {
        imprimir_avisos();
        struct sockaddr_in rem;
        socklen_t largo_rem = sizeof(rem);
        int n = recvfrom(s_sock, buf, sizeof(buf), 0, (struct sockaddr *)&rem, &largo_rem);
        if (n < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                vTaskDelay(pdMS_TO_TICKS(10)); /* error de la pila de red: no girar en vacio */
            }
            continue;
        }
        int64_t llegada = esp_timer_get_time();
        uint32_t c0 = esp_cpu_get_cycle_count();
        procesar_datagrama(buf, (size_t)n, &rem, llegada);
        med_registrar(&t->ejec, esp_cpu_get_cycle_count() - c0);
    }
}

static bool destino_telemetria(struct sockaddr_in *dst)
{
    taskENTER_CRITICAL(&s_mux);
    uint32_t ip = (s_red.ip_filtro != 0) ? s_red.ip_filtro : s_red.ip_pc;
    bool conectada = s_red.conectada;
    taskEXIT_CRITICAL(&s_mux);
    if (!conectada || ip == 0) {
        return false;
    }
    memset(dst, 0, sizeof(*dst));
    dst->sin_family = AF_INET;
    dst->sin_port = htons(CONFIG_STRIKER_PUERTO_TELEMETRIA);
    dst->sin_addr.s_addr = ip;
    return true;
}

void tarea_telemetria(void *arg)
{
    tarea_info_t *t = (tarea_info_t *)arg;
    static char json[256];

    xEventGroupWaitBits(eg_system, EG_INICIO_LISTO, pdFALSE, pdTRUE, portMAX_DELAY);
    s_sock_tel = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

    for (;;) {
        trama_tel_t tr;
        size_t n = xMessageBufferReceive(mbuf_telemetry, &tr, sizeof(tr), portMAX_DELAY);
        uint32_t c0 = esp_cpu_get_cycle_count();
        struct sockaddr_in dst;
        if (n == sizeof(tr) && s_sock_tel >= 0 && destino_telemetria(&dst)) {
            int largo = proto_tel(json, sizeof(json), (uint32_t)(tr.t_us / 1000), modos_nombre((modo_t)tr.modo),
                                  supervisor_nombre_falla((falla_t)tr.falla), nav_fin_texto(tr.fin_ruta), tr.pose);
            bool ok = largo > 0 && largo < (int)sizeof(json) &&
                      sendto(s_sock_tel, json, (size_t)largo, 0, (struct sockaddr *)&dst, sizeof(dst)) == largo;
            taskENTER_CRITICAL(&s_mux);
            if (ok) {
                s_red.tel_enviadas++;
            } else {
                s_red.tel_fallidas++;
            }
            taskEXIT_CRITICAL(&s_mux);
        }
        med_registrar(&t->ejec, esp_cpu_get_cycle_count() - c0);
    }
}

void red_estado(estado_red_t *e)
{
    taskENTER_CRITICAL(&s_mux);
    *e = s_red;
    taskEXIT_CRITICAL(&s_mux);
}

void red_reiniciar_contadores(void)
{
    taskENTER_CRITICAL(&s_mux);
    s_red.datagramas = 0;
    s_red.latidos = 0;
    s_red.latidos_perdidos = 0;
    s_red.seq_reiniciado = 0;
    s_red.invalidos = 0;
    s_red.rechazados_ip = 0;
    s_red.sin_soporte = 0;
    s_red.cola_llena = 0;
    s_red.acks = 0;
    s_red.intervalos = 0;
    s_red.intervalo_suma_us = 0;
    s_red.intervalo_min_us = 0;
    s_red.intervalo_max_us = 0;
    s_red.pausas = 0;
    s_red.tel_enviadas = 0;
    s_red.tel_fallidas = 0;
    s_red.t_ultimo_latido_us = 0;
    taskEXIT_CRITICAL(&s_mux);
}

bool red_rssi(int *rssi, int *canal)
{
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
        return false;
    }
    *rssi = ap.rssi;
    *canal = ap.primary;
    return true;
}
