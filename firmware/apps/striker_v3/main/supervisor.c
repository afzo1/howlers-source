/*
 * Striker v3 - T_supervisor (Core 0, prioridad 19).
 *
 * Despierta cada 20 ms, cuando llega un comando a q_cmd o con un aviso de
 * T_ctrl, y tambien justo cuando vence el plazo del enlace: asi detecta la
 * perdida del latido con 1 ms de resolucion y no con los 20 ms del ciclo.
 *
 * Toda transicion la decide striker::next() (modos.h). Al entrar en un modo
 * armado arma los motores y al salir los desarma (parada en el acto). Desde
 * P4a, en Calibracion acepta ordenes de prueba de un motor por la consola
 * (comando "motor"), con limite de potencia y de duracion; T_ctrl las aplica
 * y T_supervisor vigila que terminen a tiempo. Teleop, Ruta y Autotune
 * todavia no mueven nada.
 *
 * Desde P4b: los encoders son reales (el ULP los lee) y cuentan en la guarda
 * de sensores; con los motores armados, el ULP vigila el latido de T_ctrl y
 * T_supervisor atiende su aviso (parada y Falla). Cada 10 s calibra el reloj
 * del ULP. Tras cada orden de prueba escribe la velocidad media medida.
 *
 * Desde P4c: la IMU TM151 tambien es real. La guarda de sensores pide
 * encoders al dia e IMU al dia (muestra cruda de hace 50 ms o menos); en
 * Teleop, Ruta o Autotune, 500 ms sin datos de la IMU llevan a Falla
 * (sensores), con 1 ms de resolucion. 'simular imu muda' prueba esa falla.
 *
 * Desde P5a: guarda las ganancias del PID de cada rueda (las iniciales de
 * robot.cpp al arrancar; 'pid' las cambia) y las publica en mb_gains. En
 * Calibracion acepta escalones de velocidad de una rueda por la consola
 * ('escalon'), con los mismos limites que 'motor'; T_ctrl corre el PID y
 * registra la respuesta, y al terminar T_supervisor escribe sus metricas.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "almacen.h"
#include "autotune.h"
#include "encoders.h"
#include "imu.h"
#include "medicion.h"
#include "motores.h"
#include "nav.h"
#include "primitivas.h"
#include "protocolo.h"
#include "red.h"
#include "supervisor.h"
#include "tareas.h"

#define CONTEO_US 10000000 /* comando "conteo": una linea cada 10 s */
/* Si T_ctrl no termina una orden de prueba a los 50 ms de su plazo, la
 * detiene T_supervisor y pasa a Falla (respaldo: no deberia pasar nunca). */
#define MARGEN_PRUEBA_US 50000
#define CALIBRAR_ULP_US  10000000 /* reloj del ULP: cada 10 s (seccion 4.8.3) */
/* prueba_vigilancia: si el ULP no avisa en este tiempo, la prueba falla y
 * T_ctrl vuelve a latir (no deberia pasar nunca: el aviso llega a los 60 ms). */
#define PLAZO_VIGILANCIA_US 500000
/* Medida de una orden de prueba: T_ctrl la cierra 1 ms despues de terminarla;
 * si no esta en este plazo, no se escribe. */
#define PLAZO_MEDIDA_US 200000
/* Escalon de velocidad (P5a): consigna de 1 a 20 rad/s (las del autotuning
 * llegan a ~17-20; con el limite de potencia, las altas se quedan cortas) y
 * de 1 s al limite de duracion (las metricas usan el ultimo 20 %). */
#define ESCALON_MIN_RAD_S 1.0f
#define ESCALON_MAX_RAD_S 20.0f
#define ESCALON_MIN_MS 1000
/* IMU sin respuesta en un modo que mueve el robot: SensorFault (Entrega 1,
 * seccion 3.10). */
#define IMU_FALLA_MS 500
/* Para escribir en la consola que la IMU dejo de responder. */
#define IMU_PERDIDA_MS 100
/* En el arranque, espera hasta esto la primera respuesta de la IMU. */
#define IMU_ESPERA_ARRANQUE_MS 300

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

/* Ordenes de prueba de motor (P4a). */
static uint32_t s_seq_buzon_motor;  /* seq de la ultima orden puesta en mb_motor_test */
static bool s_prueba_activa;        /* hay una orden con potencia que T_ctrl debe terminar */
static uint32_t s_prueba_seq;
static int s_prueba_motor;          /* 1..3 */
static int64_t s_prueba_fin_us;     /* plazo segun T_supervisor */
static uint32_t s_fin_visto;        /* ultimo motores_fin() revisado */
static uint32_t s_medida_seq;       /* orden cuya medida falta escribir (0 = ninguna) */
static int64_t s_medida_hasta_us;
static bool s_prueba_escalon;       /* la orden activa es un escalon de velocidad (P5a) */
static bool s_prueba_autotune;      /* la orden activa es una pasada del autotuning (P5b) */
static bool s_prueba_nav;           /* la orden activa es de Teleop o Ruta (P6b) */
/* Teleop por la red (P6a): cada 'vel' de la PC vale VEL_RED_VIGENCIA_MS y
 * corre el fin de la orden de motor a VEL_RED_ORDEN_MS desde ahora. */
#define VEL_RED_VIGENCIA_MS 250
#define VEL_RED_ORDEN_MS    1000
#define VEL_RED_SOLTAR_US   500000 /* tras un corte: 0,5 s sin 'vel' (o un 'vel' en cero) */
static bool s_teleop_red;           /* la orden nav activa es una teleop de la red */
static bool s_teleop_red_bloqueada; /* se corto (atasco, parar, enlace...): hasta que la PC suelte los mandos */
static int s_teleop_red_lim;
static uint32_t s_teleop_red_vel;   /* 'vel' recibidos en la sesion */
static int64_t s_teleop_red_t0_us;
static int64_t s_t_vel_red_us;      /* ultimo 'vel' de la red */
static int64_t s_t_rechazo_vel_us;  /* para escribir a lo sumo un rechazo por segundo */
static bool s_ruta_activa;          /* se espera el fin de una ruta de T_nav (P6b) */
static uint16_t s_ruta_seq;         /* ruta_seq de T_nav al pedirla */
static int64_t s_ruta_t0_us;
static uint32_t s_escalon_seq;      /* escalon cuyas metricas faltan escribir (0 = ninguno) */
static int64_t s_escalon_hasta_us;

/* Ganancias del PID de cada rueda (P5a), en el orden R, L, B. */
static float s_kp[3], s_ki[3], s_kd[3];
static uint32_t s_ver_ganancias;
static uint8_t s_fuente_ganancias;  /* 0 = iniciales, 1 = consola, 2 = autotuning (P5b), 3 = banco */
/* Guardado en NVS (P5b): las ganancias se escriben en Idle, con los motores
 * desarmados y 2 s despues del ultimo cambio; T_storage hace la escritura. */
#define GUARDAR_TRAS_US 2000000
/* Autotune sin limite pedido: 30 %, como en la guia 9 (D29). */
#define AUTOTUNE_LIMITE_DEFECTO 30
#define ESPERA_GUARDADO_US 10000000
static int64_t s_cambio_ganancias_us;
static uint32_t s_ver_pedida;
static int64_t s_pedido_us;

/* Sesion de autotuning (P5b, D38). La dirige T_supervisor: T_autotune habla
 * con el servidor y T_ctrl recorre la trayectoria. */
static supervisor_autotune_t s_at;
static int64_t s_at_pausa_hasta_us;
static portMUX_TYPE s_at_mux = portMUX_INITIALIZER_UNLOCKED;
#define PAUSA_AUTOTUNE_US 500000 /* entre pasadas, como el banco */
#define MAX_PASADAS_AUTOTUNE 4    /* el banco hace 2; si el servidor no converge, se corta */

/* Rango seguro de las ganancias que llegan del servidor (README del banco,
 * 7.7: de ~0,25 a 4 veces las del banco). El servidor no las acota: solo les
 * quita el signo. Orden R, L, B. */
static const float KP_MIN[3] = {0.6f, 0.6f, 0.7f}, KP_MAX[3] = {10.0f, 10.0f, 11.0f};
static const float KI_MAX[3] = {0.01f, 0.013f, 0.009f};
static const float KD_MAX[3] = {0.008f, 0.009f, 0.014f};

static void fin_de_pasada(int64_t ahora, uint8_t motivo);

/* Vigilante del ULP (P4b). */
static bool s_vig_prueba;           /* prueba_vigilancia en curso: no se confirma el aviso */
static int64_t s_vig_prueba_t0_us;
static int64_t s_proxima_cal_us;    /* proxima calibracion del reloj del ULP */

/* IMU (P4c). */
static bool s_imu_respondia;        /* para escribir solo los cambios */
static bool s_imu_alguna;           /* ya respondio alguna vez */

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

static const char *nombre_reinicio(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:
        return "encendido";
    case ESP_RST_SW:
        return "por software (como el del vigilante)";
    case ESP_RST_PANIC:
        return "por una falla del programa";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
        return "por un perro guardian";
    case ESP_RST_BROWNOUT:
        return "caida de tension";
    case ESP_RST_EXT:
        return "boton RST";
    default:
        return "otro";
    }
}

static bool latido_vigente(int64_t ahora)
{
    return s_hay_latido && (ahora - s_t_latido_us) < PLAZO_ENLACE_US;
}

/* Con robot, encoders e IMU son reales; sin robot (segunda placa) se simulan
 * con 'simular sensores', como en P3b. */
static bool sensores_listos(void)
{
    if (encoders_hay()) {
        return encoders_ok() && imu_al_dia();
    }
    return s_sim_sensores;
}

/* Modos en que el robot se mueve (los que piden sensores para entrar). */
static bool en_movimiento(modo_t m)
{
    return m == MODO_TELEOP || m == MODO_RUTA || m == MODO_AUTOTUNE;
}

/* La causa de la falla ya no esta? */
static bool falla_resuelta(void)
{
    switch (s_falla) {
    case FALLA_SENSORES:
        return sensores_listos();
    case FALLA_DESBORDE:
        return true; /* pasajera: basta con que el operador rearme */
    case FALLA_ULP:
        return encoders_ok(); /* el ULP volvio a publicar rondas */
    case FALLA_ARRANQUE:
        return false; /* hay que reiniciar la placa */
    default:
        return true;
    }
}

/* P6b: estimador sano en T_nav, con geometria y encoders, hace menos de 100 ms. */
static bool estimador_listo(int64_t ahora)
{
    estado_nav_t ns;
    if (xQueuePeek(mb_nav_status, &ns, 0) != pdTRUE) {
        return false;
    }
    return ns.estimador_sano && ahora - ns.t_us < 100000;
}

static guardas_t guardas(int64_t ahora)
{
    guardas_t g = {
        .bateria_ok = true,              /* E2: no hay medicion de bateria (D18) */
        .sensores_ok = sensores_listos(),
        .enlace_ok = latido_vigente(ahora),
        .estimador_listo = s_sim_estimador || estimador_listo(ahora),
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
        .version_ganancias = s_ver_ganancias,
        .fuente_ganancias = s_fuente_ganancias,
    };
    for (int i = 0; i < 3; i++) {
        p.kp[i] = s_kp[i];
        p.ki[i] = s_ki[i];
        p.kd[i] = s_kd[i];
    }
    if (xSemaphoreTake(mx_params, pdMS_TO_TICKS(20)) == pdTRUE) {
        s_params = p;
        xSemaphoreGive(mx_params);
    }
}

/* Pone una orden en mb_motor_test (T_ctrl la ve en su siguiente activacion).
 * Devuelve su seq. */
static uint32_t escribir_orden_motor(const float pct[3], uint32_t duracion_ms)
{
    orden_motor_t o = {
        .pct = {pct[0], pct[1], pct[2]},
        .seq = ++s_seq_buzon_motor,
        .duracion_ms = duracion_ms,
    };
    xQueueOverwrite(mb_motor_test, &o);
    return o.seq;
}

/* Orden de velocidad de una rueda (P5a). La salida de su PID queda entre 0
 * y +limite (o entre -limite y 0). Devuelve su seq. */
static uint32_t escribir_orden_velocidad(int rueda, float consigna, uint32_t duracion_ms)
{
    orden_motor_t o = {
        .seq = ++s_seq_buzon_motor,
        .duracion_ms = duracion_ms,
        .tipo = ORDEN_VELOCIDAD,
        .rueda = (uint8_t)rueda,
        .consigna_rad_s = consigna,
        .limite_pct = (float)motores_limite_pct(),
    };
    xQueueOverwrite(mb_motor_test, &o);
    return o.seq;
}

static uint32_t escribir_orden_autotune(float escala, int limite)
{
    orden_motor_t o = {
        .seq = ++s_seq_buzon_motor,
        .duracion_ms = motores_duracion_autotune_ms() + 100, /* la termina antes la trayectoria */
        .tipo = ORDEN_AUTOTUNE,
        .consigna_rad_s = escala,
        .limite_pct = (float)limite, /* T_ctrl lo recorta al techo de menuconfig */
    };
    xQueueOverwrite(mb_motor_test, &o);
    return o.seq;
}

/* Publica las ganancias vigentes para T_ctrl y para la consola. */
static void publicar_ganancias(void)
{
    motores_publicar_ganancias(s_kp, s_ki, s_kd, s_ver_ganancias, s_fuente_ganancias);
    guardar_params();
    s_cambio_ganancias_us = esp_timer_get_time();
}

/* Pide a T_storage guardar las ganancias si cambiaron: solo en Idle, con los
 * motores desarmados y 2 s despues del ultimo cambio (asi una serie de 'pid'
 * se escribe una vez). Si T_storage no la escribio en 10 s, se pide otra vez;
 * si fallo, se espera al proximo cambio. */
static void revisar_guardado(int64_t ahora)
{
    const uint32_t v = s_ver_ganancias;
    if (v == almacen_version_guardada() || v == almacen_version_fallida()) {
        return;
    }
    if (s_modo != MODO_IDLE || motores_armados() || ahora - s_cambio_ganancias_us < GUARDAR_TRAS_US) {
        return;
    }
    if (v == s_ver_pedida && ahora - s_pedido_us < ESPERA_GUARDADO_US) {
        return; /* pedido en curso */
    }
    if (almacen_pedir_guardar_ganancias(v)) {
        s_ver_pedida = v;
        s_pedido_us = ahora;
    }
}

/* Las del banco para las tres ruedas. */
static void ganancias_del_banco(void)
{
    for (int i = 0; i < 3; i++) {
        motores_ganancias_banco(i, &s_kp[i], &s_ki[i], &s_kd[i]);
    }
    s_ver_ganancias++;
    s_fuente_ganancias = 3;
    publicar_ganancias();
}

/* Las iniciales (robot.cpp) para las tres ruedas. */
static void ganancias_iniciales(void)
{
    for (int i = 0; i < 3; i++) {
        motores_ganancias_iniciales(i, &s_kp[i], &s_ki[i], &s_kd[i]);
    }
    s_ver_ganancias++;
    s_fuente_ganancias = 0;
    publicar_ganancias();
}

/* Deja de seguir la orden de prueba y escribe por que termino: el motivo que
 * publico T_ctrl si ya la termino, o el texto dado (NULL = nada). */
static void cerrar_prueba(int64_t ahora, const char *texto)
{
    uint32_t fin = motores_fin();
    const char *que = s_prueba_nav ? (s_modo == MODO_RUTA ? "ruta: orden" : "teleop: orden")
                      : s_prueba_autotune ? "autotune: pasada" : (s_prueba_escalon ? "escalon rueda" : "motor");
    const bool era_autotune = s_prueba_autotune;
    const bool era_nav = s_prueba_nav;
    s_prueba_nav = false;
    uint8_t motivo_fin = PM_FIN_DESARMADO; /* si T_ctrl no la termino, la corto la salida del modo */
    s_prueba_activa = false;
    s_prueba_autotune = false;
    if (!era_autotune && !era_nav && encoders_hay() && encoders_inicio_ok()) {
        s_medida_seq = s_prueba_seq; /* T_ctrl la mide; se escribe al estar lista */
        s_medida_hasta_us = ahora + PLAZO_MEDIDA_US;
    }
    if (s_prueba_escalon) {
        s_prueba_escalon = false;
        s_escalon_seq = s_prueba_seq; /* metricas en cuanto T_ctrl cierre el registro */
        s_escalon_hasta_us = ahora + PLAZO_MEDIDA_US;
    }
    if ((fin >> 8) == (s_prueba_seq & 0xFFFFFFu)) {
        s_fin_visto = fin;
        uint8_t motivo = (uint8_t)(fin & 0xFFu);
        motivo_fin = motivo;
        if (motivo != PM_FIN_REEMPLAZADA) {
            sup_log(ahora, "%s %d: %s; ESC en parada", que, s_prueba_motor, motores_texto_fin(motivo));
        }
        float ar, ay, au;
        const int rueda = motores_ultimo_atasco(&ar, &ay, &au);
        if (motivo == PM_FIN_ATASCO && rueda >= 0 && rueda < 3 && (era_autotune || era_nav)) {
            static const char *const RUEDA[] = {"R", "L", "B"};
            sup_log(ahora, "  rueda %s: consigna %+.1f rad/s, medida %+.1f rad/s, salida %+.0f %%", RUEDA[rueda],
                    (double)ar, (double)ay, (double)au);
        }
    } else if (texto != NULL) {
        sup_log(ahora, "%s %d: %s; ESC en parada", que, s_prueba_motor, texto);
    }
    if (era_autotune) {
        fin_de_pasada(ahora, motivo_fin);
    }
    if (era_nav && s_teleop_red) {
        s_teleop_red = false;
        /* Solo el fin normal (la PC dejo de mandar 'vel') deja abrir otra
         * sesion enseguida; tras un corte, la PC debe soltar los mandos. */
        s_teleop_red_bloqueada = (motivo_fin != PM_FIN_TIEMPO);
        sup_log(ahora, "  teleop de la red: %lu 'vel' en %.1f s%s", (unsigned long)s_teleop_red_vel,
                (double)(ahora - s_teleop_red_t0_us) / 1e6,
                s_teleop_red_bloqueada ? "; la siguiente espera a que la PC suelte los mandos" : "");
    }
}

/* Cambia el modo y lo publica. Orden pensado para la seguridad: al salir de
 * un modo armado, ARMADO se apaga y los ESC pasan a parada antes de cambiar
 * el bit del modo; al entrar, ARMADO se prende al final. En cada cambio se
 * cancela cualquier orden de prueba que quede en el buzon. */
static void cambiar_modo(modo_t nuevo, int64_t ahora)
{
    static const float CERO[3] = {0.0f, 0.0f, 0.0f};
    if (s_modo == MODO_AUTOTUNE && nuevo != MODO_AUTOTUNE && s_at.activa) {
        /* parar, enlace perdido o falla: se corta la sesion antes de cerrar su pasada
         * (si termino sola, ya no estaba activa) */
        taskENTER_CRITICAL(&s_at_mux);
        s_at.activa = false;
        s_at.fase = AT_FASE_LIBRE;
        taskEXIT_CRITICAL(&s_at_mux);
        autotune_cerrar();
        sup_log(ahora, "autotune: sesion %lu cortada al salir del modo (autotune -> %s)", (unsigned long)s_at.sesion,
                modos_nombre(nuevo));
    }
    if (!modos_armado(nuevo)) {
        xEventGroupClearBits(eg_mode, EG_ARMADO);
        motores_desarmar(); /* parada en el acto, desde este nucleo */
        /* Desarmar apaga el vigilante del ULP (la CPU esta viva). En
         * prueba_vigilancia sigue activo: lo que se prueba es que el ULP
         * reinicie el chip, con los ESC ya en parada. */
        if (!s_vig_prueba) {
            encoders_vigilancia(false);
        }
        if (s_prueba_activa) {
            char texto[48];
            snprintf(texto, sizeof(texto), "detenido al salir de %s", modos_nombre(s_modo));
            cerrar_prueba(ahora, texto);
        }
    }
    escribir_orden_motor(CERO, 0);
    xEventGroupClearBits(eg_mode, EG_MODOS_TODOS & ~EG_MODO(nuevo));
    xEventGroupSetBits(eg_mode, EG_MODO(nuevo));
    if (modos_armado(nuevo)) {
        xEventGroupSetBits(eg_mode, EG_ARMADO);
        motores_armar();
        encoders_vigilancia(true); /* el ULP vigila el latido de T_ctrl */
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
        sup_log(ahora, "simulacion: sensores listos (sin robot, como en P3b)");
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
    case SIM_IMU_MUDA:
    case SIM_IMU_NORMAL: {
        bool muda = ((sim_t)c->arg == SIM_IMU_MUDA);
        if (!imu_hay() || !imu_inicio_ok()) {
            sup_log(ahora, "simulacion: no hay IMU que silenciar (sin robot o sin UART)");
            break;
        }
        imu_simular_muda(muda);
        if (muda) {
            sup_log(ahora, "simulacion: IMU muda; T_imu descarta lo que llega de la TM151%s",
                    en_movimiento(s_modo) ? " (en movimiento: falla a los 500 ms)" : "");
        } else {
            sup_log(ahora, "simulacion: IMU normal; T_imu vuelve a leer la TM151");
        }
        break;
    }
    }
    guardar_params();
}

/* Orden de prueba de un motor (solo consola, solo en Calibracion). La
 * consola ya limito potencia y duracion; aqui se vuelve a revisar todo. */
static void probar_motor(const comando_t *c, int64_t ahora)
{
    int n = c->arg;
    int pct = c->valor;
    uint32_t ms = c->duracion_ms;
    const char *motivo = NULL;
    if (c->origen != ORIGEN_CONSOLA) {
        motivo = "solo desde la consola";
    } else if (!motores_hay_robot()) {
        motivo = "sin robot: elija Striker 1 en menuconfig";
    } else if (!motores_listos()) {
        motivo = "los ESC no se configuraron (ver el arranque)";
    } else if (s_modo != MODO_CALIBRACION) {
        motivo = "solo en modo calibracion";
    } else if (n < 1 || n > 3) {
        motivo = "motor fuera de rango (1 a 3)";
    } else if (abs(pct) > motores_limite_pct()) {
        motivo = "potencia por encima del limite";
    } else if (ms < 100 || ms > (uint32_t)motores_limite_ms()) {
        motivo = "duracion fuera del limite";
    }
    if (motivo != NULL) {
        sup_log(ahora, "consola pide motor %d: rechazado (%s); sigue en %s", n, motivo, modos_nombre(s_modo));
        return;
    }
    float v[3] = {0.0f, 0.0f, 0.0f};
    v[n - 1] = (float)pct;
    uint32_t seq = escribir_orden_motor(v, ms);
    s_prueba_escalon = false; /* si habia un escalon, esta orden lo reemplaza */
    if (pct == 0) {
        s_prueba_activa = false;
        sup_log(ahora, "consola: motor %d, %s, al 0 %%: ESC en parada; sigue en %s", n, motores_nombre(n - 1),
                modos_nombre(s_modo));
        return;
    }
    uint16_t acelerador = 0, sentido = 0;
    motores_anchos((float)pct, &acelerador, &sentido);
    s_prueba_activa = true;
    s_prueba_seq = seq;
    s_prueba_motor = n;
    s_prueba_fin_us = ahora + (int64_t)ms * 1000;
    sup_log(ahora, "consola: motor %d, %s, al %d %% %s durante %lu ms (acelerador %u us, sentido %u us)", n,
            motores_nombre(n - 1), abs(pct), pct < 0 ? "atras" : "adelante", (unsigned long)ms,
            (unsigned)acelerador, (unsigned)sentido);
}

/* ---------------------------------------------------------------------- */
/* Teleop y Ruta por consola (P6b)                                         */
/* ---------------------------------------------------------------------- */

#define VEL_MIN_MS 100
#define VEL_MAX_MS 10000
#define VEL_FRENADO_MS 300   /* tras la velocidad, consigna cero para frenar */
#define RUTA_MARGEN_MS 2000  /* T_nav la termina 0,5 s despues de su duracion */

static uint32_t s_nav_ordenes;

/* prolongar (P6a): no es una orden nueva; corre el fin de la activa. */
static uint32_t escribir_orden_nav(uint32_t duracion_ms, int limite, bool prolongar)
{
    orden_motor_t o = {
        .seq = ++s_seq_buzon_motor,
        .duracion_ms = duracion_ms,
        .tipo = ORDEN_NAV,
        .prolongar = prolongar ? 1 : 0,
        .limite_pct = (float)limite, /* T_ctrl lo recorta al techo de menuconfig */
    };
    xQueueOverwrite(mb_motor_test, &o);
    return o.seq;
}

/* La velocidad de Teleop para T_nav: vale vigencia_ms desde ahora. */
static void publicar_vel(float vx, float vy, float w, uint32_t vigencia_ms, int64_t ahora)
{
    orden_ctrl_t o = {
        .modo = (uint8_t)s_modo,
        .falla = (uint8_t)s_falla,
        .seq = ++s_seq_orden,
        .t_us = ahora,
        .vx_m_s = vx,
        .vy_m_s = vy,
        .w_rad_s = w,
        .vigencia_ms = vigencia_ms,
    };
    xQueueOverwrite(mb_ctrl_cmd, &o);
}

static void seguir_orden_nav(uint32_t seq, uint32_t duracion_ms, int64_t ahora)
{
    s_prueba_activa = true;
    s_prueba_nav = true;
    s_prueba_escalon = false;
    s_prueba_autotune = false;
    s_prueba_seq = seq;
    s_prueba_motor = (int)(++s_nav_ordenes);
    s_prueba_fin_us = ahora + (int64_t)duracion_ms * 1000;
}

/* Revisiones comunes de 'vel' y 'ruta' (consola o red). */
static const char *motivo_nav(const comando_t *c, int lim)
{
    if (!motores_hay_robot()) {
        return "sin robot: elija Striker 1 en menuconfig";
    }
    if (!motores_listos()) {
        return "los ESC no se configuraron (ver el arranque)";
    }
    if (s_prueba_activa && !s_prueba_nav) {
        return "hay otra orden en curso";
    }
    if (c->origen == ORIGEN_CONSOLA && s_teleop_red) {
        return "la PC esta teleoperando el robot";
    }
    if (lim < 10 || lim > motores_limite_autotune_pct()) {
        return "limite de potencia fuera de rango (10 al techo de menuconfig)";
    }
    return NULL;
}

/* 'vel' de la PC (P6a). La primera abre una sesion de teleop con una orden de
 * motor de 1 s; cada una de las siguientes publica la velocidad (vale 250 ms)
 * y corre el fin de esa orden a 1 s desde ahora, sin reiniciar los PID. Si la
 * PC deja de mandar 'vel', el robot frena a los 250 ms y vuelve a Idle al
 * segundo. Despues de un corte (atasco, parar, enlace o falla), la sesion
 * siguiente espera a que la PC suelte los mandos: 0,5 s sin 'vel' o un 'vel'
 * en cero. */
static void pedir_vel_red(const comando_t *c, int64_t ahora)
{
    const float vx = c->f[0];
    const float vy = c->f[1];
    const float w = c->f[2];
    const bool cero = (vx == 0.0f && vy == 0.0f && w == 0.0f);
    const int64_t pausa = ahora - s_t_vel_red_us;
    s_t_vel_red_us = ahora;
    if (s_teleop_red_bloqueada && (cero || pausa >= VEL_RED_SOLTAR_US)) {
        s_teleop_red_bloqueada = false;
    }
    float r, l, vmax, wmax;
    bool geo_ok;
    nav_geometria(&r, &l, &geo_ok);
    nav_limites(&vmax, &wmax);
    const char *motivo = NULL;
    if (s_teleop_red) {
        if (s_modo != MODO_TELEOP) {
            motivo = "la teleoperacion ya termino"; /* no deberia pasar: al salir de Teleop se cierra */
        }
    } else {
        motivo = motivo_nav(c, c->valor);
        if (motivo == NULL) {
            if (s_teleop_red_bloqueada) {
                motivo = "suelte los mandos: la teleoperacion anterior se corto";
            } else if (s_prueba_nav) {
                motivo = "hay una orden de la consola en curso";
            } else if (s_modo != MODO_IDLE && s_modo != MODO_TELEOP) {
                motivo = "solo desde idle o teleop";
            } else if (!geo_ok) {
                motivo = "geometria sin medir: use 'geometria <r_cm> <L_cm>' en la consola";
            }
        }
    }
    if (motivo == NULL && (!(sqrtf(vx * vx + vy * vy) <= vmax) || !(fabsf(w) <= wmax))) {
        motivo = "velocidad fuera de rango";
    }
    if (motivo == NULL && !s_teleop_red && cero) {
        responder(c, true, ""); /* en cero no se abre una sesion: no hay nada que mover */
        return;
    }
    if (motivo == NULL && !s_teleop_red && s_modo != MODO_TELEOP) {
        guardas_t g = guardas(ahora);
        const char *m = modos_motivo(s_modo, EV_CMD_TELEOP, &g);
        if (aplicar(EV_CMD_TELEOP, FALLA_NINGUNA, ahora) != MODO_TELEOP) {
            motivo = m ? m : "no permitido";
        }
    }
    if (motivo != NULL) {
        if (ahora - s_t_rechazo_vel_us >= 1000000) {
            s_t_rechazo_vel_us = ahora;
            sup_log(ahora, "PC pide vel: rechazado (%s); sigue en %s", motivo, modos_nombre(s_modo));
        }
        responder(c, false, motivo);
        return;
    }
    publicar_vel(vx, vy, w, VEL_RED_VIGENCIA_MS, ahora);
    if (!s_teleop_red) {
        seguir_orden_nav(escribir_orden_nav(VEL_RED_ORDEN_MS, c->valor, false), VEL_RED_ORDEN_MS, ahora);
        s_teleop_red = true;
        s_teleop_red_lim = c->valor;
        s_teleop_red_vel = 1;
        s_teleop_red_t0_us = ahora;
        sup_log(ahora, "PC: teleop %lu por la red (salida hasta %d %%): cada 'vel' vale %d ms; sin 'vel' por %d ms, idle",
                (unsigned long)s_nav_ordenes, c->valor, VEL_RED_VIGENCIA_MS, VEL_RED_ORDEN_MS);
    } else {
        s_teleop_red_vel++;
        /* Solo cuando T_ctrl ya tomo la orden de la sesion: si la
         * prolongacion llegara antes, T_ctrl la descartaria (no habria orden
         * activa) y la sesion no empezaria. */
        if (motores_orden_activa() == s_prueba_seq) {
            escribir_orden_nav(VEL_RED_ORDEN_MS, s_teleop_red_lim, true);
            s_prueba_fin_us = ahora + (int64_t)VEL_RED_ORDEN_MS * 1000;
        }
    }
    responder(c, true, "");
}

static void pedir_vel(const comando_t *c, int64_t ahora)
{
    if (c->origen == ORIGEN_RED) {
        pedir_vel_red(c, ahora);
        return;
    }
    const float vx = c->f[0];
    const float vy = c->f[1];
    const float w = c->f[2];
    const uint32_t ms = c->duracion_ms;
    const int lim = c->valor;
    float r, l, vmax, wmax;
    bool geo_ok;
    nav_geometria(&r, &l, &geo_ok);
    nav_limites(&vmax, &wmax);
    const float v = sqrtf(vx * vx + vy * vy);
    const char *motivo = motivo_nav(c, lim);
    if (motivo == NULL) {
        if (s_modo != MODO_IDLE && s_modo != MODO_TELEOP) {
            motivo = "solo desde idle o teleop";
        } else if (!geo_ok) {
            motivo = "geometria sin medir: use 'geometria <r_cm> <L_cm>'";
        } else if (!(v <= vmax) || !(fabsf(w) <= wmax)) {
            motivo = "velocidad fuera de rango";
        } else if (ms < VEL_MIN_MS || ms > VEL_MAX_MS) {
            motivo = "duracion fuera de rango (100 a 10000 ms)";
        }
    }
    if (motivo == NULL && s_modo != MODO_TELEOP) {
        guardas_t g = guardas(ahora);
        const char *m = modos_motivo(s_modo, EV_CMD_TELEOP, &g);
        if (aplicar(EV_CMD_TELEOP, FALLA_NINGUNA, ahora) != MODO_TELEOP) {
            motivo = m ? m : "no permitido";
        }
    }
    if (motivo != NULL) {
        sup_log(ahora, "consola pide vel: rechazado (%s); sigue en %s", motivo, modos_nombre(s_modo));
        return;
    }
    publicar_vel(vx, vy, w, ms, ahora);
    const uint32_t dur = ms + VEL_FRENADO_MS;
    seguir_orden_nav(escribir_orden_nav(dur, lim, false), dur, ahora);
    sup_log(ahora, "consola: teleop %lu: vx %+.2f m/s, vy %+.2f m/s, w %+.2f rad/s durante %lu ms (salida hasta %d %%); "
                   "luego idle",
            (unsigned long)s_nav_ordenes, (double)vx, (double)vy, (double)w, (unsigned long)ms, lim);
}

static const char *nombre_ruta(int t)
{
    switch (t) {
    case RUTA_RECTA:
        return "recta";
    case RUTA_CIRCULO_ANTIHORARIO:
        return "circulo antihorario";
    case RUTA_CIRCULO_HORARIO:
        return "circulo horario";
    case RUTA_OCHO:
        return "ocho";
    case RUTA_CUADRADO:
        return "cuadrado";
    case RUTA_PUNTOS:
        return "por puntos";
    default:
        return "?";
    }
}

static void pedir_ruta(const comando_t *c, int64_t ahora)
{
    static float pts[PROTO_MAX_PUNTOS][4]; /* solo T_supervisor */
    const char *quien = (c->origen == ORIGEN_RED) ? "PC" : "consola";
    const int lim = c->valor;
    char err[160] = "";
    float dur = 0.0f;
    int n = 0;
    const char *motivo = motivo_nav(c, lim);
    if (motivo == NULL && s_modo != MODO_IDLE) {
        motivo = "solo desde idle";
    }
    if (motivo == NULL && c->arg == RUTA_PUNTOS) {
        if (c->origen != ORIGEN_RED || !red_puntos(c->duracion_ms, pts, &n)) {
            motivo = "llego otra ruta por puntos antes de empezar esta";
        } else if (!nav_preparar_puntos((const float (*)[4])pts, n, &dur, err, sizeof(err))) {
            motivo = err;
        }
    } else if (motivo == NULL &&
               !nav_preparar_ruta((ruta_t)c->arg, c->f[0], c->f[1], c->f[2], &dur, err, sizeof(err))) {
        motivo = err;
    }
    if (motivo == NULL) {
        estado_nav_t ns = {0};
        xQueuePeek(mb_nav_status, &ns, 0);
        guardas_t g = guardas(ahora);
        const char *m = modos_motivo(s_modo, EV_CMD_RUTA, &g);
        if (aplicar(EV_CMD_RUTA, FALLA_NINGUNA, ahora) != MODO_RUTA) {
            xQueueReset(mb_ruta); /* que no la tome una entrada posterior */
            motivo = m ? m : "no permitido";
        } else {
            s_ruta_activa = true;
            s_ruta_seq = ns.ruta_seq;
            s_ruta_t0_us = ahora;
        }
    }
    if (motivo != NULL) {
        sup_log(ahora, "%s pide ruta %s: rechazado (%s); sigue en %s", quien, nombre_ruta(c->arg), motivo,
                modos_nombre(s_modo));
        responder(c, false, motivo);
        return;
    }
    const uint32_t ms = (uint32_t)(dur * 1000.0f) + RUTA_MARGEN_MS;
    seguir_orden_nav(escribir_orden_nav(ms, lim, false), ms, ahora);
    if (c->arg == RUTA_PUNTOS) {
        sup_log(ahora, "%s: ruta por puntos (%d) de %.1f s (salida hasta %d %%); la pose empieza en (0, 0, 0)", quien,
                n, (double)dur, lim);
    } else {
        sup_log(ahora, "%s: ruta %s de %.1f s a %.2f m/s (salida hasta %d %%); la pose empieza en (0, 0, 0)", quien,
                nombre_ruta(c->arg), (double)dur, (double)c->f[2], lim);
    }
    responder(c, true, "");
}

/* Fin de la ruta que avisa T_nav (o que no la empezo): resultado y a Idle. */
static void revisar_ruta(int64_t ahora)
{
    if (!s_ruta_activa) {
        return;
    }
    if (s_modo != MODO_RUTA) {
        s_ruta_activa = false; /* la corto parar, el enlace o una falla (ya quedo escrito) */
        return;
    }
    estado_nav_t ns;
    if (xQueuePeek(mb_nav_status, &ns, 0) != pdTRUE) {
        return;
    }
    if (ns.ruta_seq == s_ruta_seq) {
        if (ahora - s_ruta_t0_us > 300000) {
            s_ruta_activa = false;
            modo_t despues = aplicar(EV_CMD_PARAR, FALLA_NINGUNA, ahora);
            sup_log(ahora, "ruta: T_nav no la empezo en 300 ms; ruta -> %s", modos_nombre(despues));
        }
        return;
    }
    if (ns.fin_ruta == NAV_FIN_NINGUNO) {
        return;
    }
    s_ruta_activa = false;
    nav_info_t i;
    nav_info(&i);
    static const char *const FIN[] = {"", "terminada", "abortada: error de mas de 30 cm o 30 grados por 0,5 s",
                                      "abortada: el estimador dejo de estar sano", "no habia ruta preparada",
                                      "abortada: las ruedas y la IMU giran al reves (revisar drive_sign)"};
    const char *que = (ns.fin_ruta < sizeof(FIN) / sizeof(FIN[0])) ? FIN[ns.fin_ruta] : "?";
    sup_log(ahora,
            "ruta %s; estimado frente a referencia: RMS ex %.1f cm, ey %.1f cm, eth %.1f grados; max %.1f cm y "
            "%.1f grados; %lu ciclos con una rueda en su maximo",
            que, (double)(100.0f * i.rms_ex), (double)(100.0f * i.rms_ey), (double)(57.29578f * i.rms_eth),
            (double)(100.0f * i.max_pos), (double)(57.29578f * i.max_th), (unsigned long)i.limitadas);
    modo_t despues = aplicar(EV_CMD_PARAR, FALLA_NINGUNA, ahora);
    sup_log(ahora, "ruta -> %s; 'volcar_ruta' da el registro", modos_nombre(despues));
}

/* Escalon de velocidad de una rueda con su PID (solo consola, solo en
 * Calibracion). Mismos limites que 'motor': la salida del PID no pasa del
 * limite de potencia y la orden no pasa del limite de duracion. */
static void probar_escalon(const comando_t *c, int64_t ahora)
{
    int n = c->arg;
    float r = c->f[0];
    uint32_t ms = c->duracion_ms;
    float ar = (r < 0.0f) ? -r : r;
    const char *motivo = NULL;
    if (c->origen != ORIGEN_CONSOLA) {
        motivo = "solo desde la consola";
    } else if (!motores_hay_robot()) {
        motivo = "sin robot: elija Striker 1 en menuconfig";
    } else if (!motores_listos()) {
        motivo = "los ESC no se configuraron (ver el arranque)";
    } else if (s_modo != MODO_CALIBRACION) {
        motivo = "solo en modo calibracion";
    } else if (n < 1 || n > 3) {
        motivo = "rueda fuera de rango (1 a 3)";
    } else if (!encoders_ok()) {
        motivo = "sin encoders al dia: el PID no tendria medida";
    } else if (!(ar >= ESCALON_MIN_RAD_S && ar <= ESCALON_MAX_RAD_S)) {
        motivo = "consigna fuera de rango (1 a 20 rad/s, con signo)";
    } else if (ms < ESCALON_MIN_MS || ms > (uint32_t)motores_limite_ms()) {
        motivo = "duracion fuera del limite";
    }
    if (motivo != NULL) {
        sup_log(ahora, "consola pide escalon en la rueda %d: rechazado (%s); sigue en %s", n, motivo,
                modos_nombre(s_modo));
        return;
    }
    int i = n - 1;
    uint32_t seq = escribir_orden_velocidad(i, r, ms);
    s_prueba_activa = true;
    s_prueba_escalon = true;
    s_prueba_seq = seq;
    s_prueba_motor = n;
    s_prueba_fin_us = ahora + (int64_t)ms * 1000;
    sup_log(ahora,
            "consola: escalon en la rueda %d, %s, de 0 a %+.2f rad/s (%.1f rpm) durante %lu ms; PID Kp %.4f Ki %.5f "
            "Kd %.5f; salida de 0 a %s%d %%",
            n, motores_nombre(i), (double)r, (double)(r * 9.5492966f), (unsigned long)ms, (double)s_kp[i],
            (double)s_ki[i], (double)s_kd[i], r < 0.0f ? "-" : "+", motores_limite_pct());
}

/* Ganancias del PID de una rueda (solo consola). arg = 0: las del banco; 4: las
 * iniciales. Se aplican desde el siguiente escalon (T_ctrl no las cambia a
 * mitad de uno). */
static void fijar_ganancias(const comando_t *c, int64_t ahora)
{
    if (c->origen != ORIGEN_CONSOLA) {
        return;
    }
    if (c->arg == 0) {
        ganancias_del_banco();
        sup_log(ahora, "PID: ganancias del banco en las 3 ruedas (version %lu)", (unsigned long)s_ver_ganancias);
        return;
    }
    if (c->arg == 4) {
        ganancias_iniciales();
        sup_log(ahora, "PID: ganancias iniciales (robot.cpp) en las 3 ruedas (version %lu)",
                (unsigned long)s_ver_ganancias);
        return;
    }
    int n = c->arg;
    if (n < 1 || n > 3 || !motores_ganancias_validas(c->f[0], c->f[1], c->f[2])) {
        sup_log(ahora, "consola pide ganancias para la rueda %d: rechazadas (rueda de 1 a 3; Kp de 0 a 20, Ki y Kd "
                       "de 0 a 0.5)", n);
        return;
    }
    s_kp[n - 1] = c->f[0];
    s_ki[n - 1] = c->f[1];
    s_kd[n - 1] = c->f[2];
    s_ver_ganancias++;
    s_fuente_ganancias = 1;
    publicar_ganancias();
    sup_log(ahora, "PID: rueda %d, %s: Kp %.4f Ki %.5f Kd %.5f (version %lu)%s", n, motores_nombre(n - 1),
            (double)s_kp[n - 1], (double)s_ki[n - 1], (double)s_kd[n - 1], (unsigned long)s_ver_ganancias,
            s_prueba_escalon ? "; se aplican desde el siguiente escalon" : "");
}

/* Metricas del ultimo escalon, en cuanto T_ctrl cierra su registro. */
static void revisar_escalon(int64_t ahora)
{
    if (s_escalon_seq == 0) {
        return;
    }
    motores_registro_t r;
    escalon_metricas_t m;
    if (!motores_registro(&r) || r.seq != s_escalon_seq || !r.completo) {
        if (ahora > s_escalon_hasta_us) {
            s_escalon_seq = 0; /* no llego: no se escribe */
        }
        return;
    }
    s_escalon_seq = 0;
    int n = r.rueda + 1;
    if (!motores_metricas(r.seq, &r, &m)) {
        sup_log(ahora, "escalon rueda %d: %lu ms registrados, muy poco para las metricas (minimo %d)", n,
                (unsigned long)r.n, ESCALON_MIN_MUESTRAS);
        return;
    }
    const char *si = "cumple", *no = "NO cumple";
    sup_log(ahora, "escalon rueda %d: consigna %+.2f rad/s; final %+.2f rad/s: error %+.1f %% (%s < %.0f %%)", n,
            (double)m.consigna, (double)m.final, (double)m.error_final_pct, escalon_cumple_error(&m) ? si : no,
            (double)ESCALON_ERROR_MAX_PCT);
    if (m.subida_ms >= 0) {
        sup_log(ahora, "escalon rueda %d: subida %ld ms, del 10 %% (%ld ms) al 90 %% (%ld ms) (%s < %d ms)", n,
                (long)m.subida_ms, (long)m.t10_ms, (long)m.t90_ms, escalon_cumple_subida(&m) ? si : no,
                ESCALON_SUBIDA_MAX_MS);
    } else {
        sup_log(ahora, "escalon rueda %d: no llego al 90 %% de la consigna (%s < %d ms de subida)", n, no,
                ESCALON_SUBIDA_MAX_MS);
    }
    sup_log(ahora, "escalon rueda %d: sobrepaso %.1f %%, pico %+.2f rad/s a los %ld ms (%s < %.0f %%)", n,
            (double)m.sobrepaso_pct, (double)m.pico, (long)m.t_pico_ms, escalon_cumple_sobrepaso(&m) ? si : no,
            (double)ESCALON_SOBREPASO_MAX_PCT);
    if (m.establecimiento_ms >= 0) {
        sup_log(ahora, "escalon rueda %d: establecimiento (+-%.0f %%) %ld ms; ruido %.3f rad/s", n,
                (double)ESCALON_BANDA_PCT, (long)m.establecimiento_ms, (double)m.ruido);
    } else {
        sup_log(ahora, "escalon rueda %d: al final seguia fuera de la banda de +-%.0f %%; ruido %.3f rad/s", n,
                (double)ESCALON_BANDA_PCT, (double)m.ruido);
    }
    sup_log(ahora, "escalon rueda %d: salida maxima %.1f %%, final %+.1f %%, %lu ms en el limite (%.0f %%)", n,
            (double)m.salida_max, (double)m.salida_final, (unsigned long)m.saturada_ms, (double)r.limite_pct);
    sup_log(ahora, "escalon rueda %d: Kp %.4f Ki %.5f Kd %.5f; %lu muestras; 'volcar' las escribe en CSV", n,
            (double)r.kp, (double)r.ki, (double)r.kd, (unsigned long)r.n);
}

/* Velocidad media que midio T_ctrl durante la ultima orden de prueba (P4b),
 * en cuanto esta lista. */
static void revisar_medida(int64_t ahora)
{
    if (s_medida_seq == 0) {
        return;
    }
    enc_medida_t m;
    if (!encoders_medida(s_medida_seq, &m)) {
        if (ahora > s_medida_hasta_us) {
            s_medida_seq = 0; /* no llego: no se escribe */
        }
        return;
    }
    s_medida_seq = 0;
    const double rpm = 60.0 / 6.283185307;
    if (m.con_cola) {
        sup_log(ahora, "motor %d: medido sin el arranque (rpm del eje de cada encoder): E1 %+.1f  E2 %+.1f  E3 %+.1f",
                s_prueba_motor, m.rad_s[0] * rpm, m.rad_s[1] * rpm, m.rad_s[2] * rpm);
    } else {
        sup_log(ahora, "motor %d: la orden fue muy corta para medir la velocidad media", s_prueba_motor);
    }
    sup_log(ahora, "motor %d: vueltas en la orden: E1 %+.2f  E2 %+.2f  E3 %+.2f; tension (mV): E1 %u..%u  E2 %u..%u  E3 %u..%u",
            s_prueba_motor, (double)m.vueltas[0], (double)m.vueltas[1], (double)m.vueltas[2], (unsigned)m.mv_min[0],
            (unsigned)m.mv_max[0], (unsigned)m.mv_min[1], (unsigned)m.mv_max[1], (unsigned)m.mv_min[2],
            (unsigned)m.mv_max[2]);
}

/* Fin de las ordenes de prueba: escribe por que termino la ultima (lo dice
 * T_ctrl) y, si T_ctrl no la termina a tiempo con los motores armados, la
 * detiene desde aqui y pasa a Falla. (Al salir del modo armado la cierra
 * cambiar_modo.) */
static void revisar_prueba(int64_t ahora)
{
    if (!s_prueba_activa) {
        return;
    }
    uint32_t fin = motores_fin();
    if (fin != s_fin_visto && (fin >> 8) == (s_prueba_seq & 0xFFFFFFu)) {
        const bool era_nav = s_prueba_nav;
        cerrar_prueba(ahora, NULL);
        if (era_nav && (s_modo == MODO_TELEOP || s_modo == MODO_RUTA)) {
            modo_t antes = s_modo;
            s_ruta_activa = false;
            modo_t despues = aplicar(EV_CMD_PARAR, FALLA_NINGUNA, ahora);
            sup_log(ahora, "%s -> %s", modos_nombre(antes), modos_nombre(despues));
        }
        return;
    }
    if (ahora > s_prueba_fin_us + MARGEN_PRUEBA_US) {
        s_prueba_activa = false;
        s_prueba_escalon = false;
        s_prueba_autotune = false;
        s_prueba_nav = false;
        if (s_teleop_red) {
            s_teleop_red = false;
            s_teleop_red_bloqueada = true;
        }
        if (modos_armado(s_modo)) {
            motores_desarmar();
            modo_t antes = s_modo;
            modo_t despues = aplicar(EV_DESBORDE_CTRL, FALLA_DESBORDE, ahora);
            sup_log(ahora, "motor %d: T_ctrl no termino la orden a tiempo; parada desde T_supervisor: %s -> %s",
                    s_prueba_motor, modos_nombre(antes), modos_nombre(despues));
        }
    }
}

/* prueba_vigilancia (P4b, solo consola): T_ctrl deja de latir y el aviso
 * del ULP no se confirma, asi que el ULP detiene los motores por medio de
 * T_supervisor y luego reinicia el chip. Solo en Calibracion. */
static void probar_vigilancia(const comando_t *c, int64_t ahora)
{
    const char *motivo = NULL;
    if (c->origen != ORIGEN_CONSOLA) {
        motivo = "solo desde la consola";
    } else if (!encoders_hay()) {
        motivo = "sin robot: el ULP no esta corriendo";
    } else if (!encoders_inicio_ok()) {
        motivo = "el ULP no arranco (ver el arranque)";
    } else if (s_modo != MODO_CALIBRACION) {
        motivo = "solo en modo calibracion, con los motores armados";
    } else if (s_vig_prueba) {
        motivo = "ya hay una prueba en curso";
    }
    if (motivo != NULL) {
        sup_log(ahora, "consola pide prueba_vigilancia: rechazado (%s); sigue en %s", motivo, modos_nombre(s_modo));
        return;
    }
    s_vig_prueba = true;
    s_vig_prueba_t0_us = ahora;
    encoders_cortar_latido(true);
    sup_log(ahora, "prueba_vigilancia: T_ctrl deja de latir. Esperado: aviso del ULP a los ~60 ms (ESC en parada y "
                   "falla) y reinicio del chip ~100 ms despues");
}

/* Aviso del vigilante del ULP: T_ctrl no lato en 60 ms con los motores
 * armados. Parada en el acto (desde este nucleo) y Falla; despues se confirma
 * el aviso para que el ULP no reinicie el chip, salvo en prueba_vigilancia. */
static void atender_vigilante(int64_t ahora)
{
    ulp_enc_diag_t d;
    ulp_enc_diag(&d);
    modo_t antes = s_modo;
    modo_t despues = aplicar(EV_DESBORDE_CTRL, FALLA_DESBORDE, ahora);
    if (modos_armado(despues)) {
        motores_desarmar(); /* respaldo: no deberia quedar armado */
    }
    sup_log(ahora, "vigilante del ULP: T_ctrl sin latido %lu rondas (%.1f ms) con los motores armados; ESC en parada: "
                   "%s -> %s",
            (unsigned long)d.vig_rondas_aviso, (double)d.vig_rondas_aviso * d.ronda_us / 1000.0, modos_nombre(antes),
            modos_nombre(despues));
    if (s_vig_prueba) {
        sup_log(ahora, "prueba_vigilancia: el aviso no se confirma; el ULP debe reiniciar el chip en ~%lu ms",
                (unsigned long)(d.limite_reinicio * d.ronda_us / 1000u));
    } else {
        encoders_confirmar();
        sup_log(ahora, "aviso confirmado: el ULP no reinicia el chip");
    }
}

/* Si el ULP no aviso (o no reinicio) a tiempo durante prueba_vigilancia,
 * la prueba falla y T_ctrl vuelve a latir. */
static void revisar_prueba_vigilancia(int64_t ahora)
{
    if (!s_vig_prueba || (ahora - s_vig_prueba_t0_us) < PLAZO_VIGILANCIA_US) {
        return;
    }
    s_vig_prueba = false;
    encoders_cortar_latido(false);
    bool hubo_aviso = (s_falla == FALLA_DESBORDE);
    modo_t antes = s_modo;
    modo_t despues = aplicar(EV_CMD_PARAR, FALLA_NINGUNA, ahora);
    encoders_vigilancia(modos_armado(despues)); /* durante la prueba quedo activo */
    sup_log(ahora, "prueba_vigilancia FALLO: %s en %lu ms; T_ctrl vuelve a latir; %s -> %s",
            hubo_aviso ? "el ULP aviso pero no reinicio el chip" : "el ULP no aviso",
            (unsigned long)(PLAZO_VIGILANCIA_US / 1000), modos_nombre(antes), modos_nombre(despues));
}

/* ---------------------------------------------------------------------- */
/* Sesion de autotuning (P5b, D38)                                         */
/* ---------------------------------------------------------------------- */

static void ip_texto(uint32_t ip, char t[16])
{
    snprintf(t, 16, "%u.%u.%u.%u", (unsigned)(ip & 0xFFu), (unsigned)((ip >> 8) & 0xFFu),
             (unsigned)((ip >> 16) & 0xFFu), (unsigned)(ip >> 24));
}

static void at_fase(at_fase_t f)
{
    taskENTER_CRITICAL(&s_at_mux);
    s_at.fase = (uint8_t)f;
    taskEXIT_CRITICAL(&s_at_mux);
}

/* Dentro del rango seguro? Si no, *rueda dice cual (0..2). */
static bool ganancias_seguras(const at_respuesta_t *r, int *rueda)
{
    for (int m = 0; m < 3; m++) {
        const bool ok = isfinite(r->kp[m]) && isfinite(r->ki[m]) && isfinite(r->kd[m]) && r->kp[m] >= KP_MIN[m] &&
                        r->kp[m] <= KP_MAX[m] && r->ki[m] >= 0.0f && r->ki[m] <= KI_MAX[m] && r->kd[m] >= 0.0f &&
                        r->kd[m] <= KD_MAX[m];
        if (!ok) {
            *rueda = m;
            return false;
        }
    }
    return true;
}

/* Termina la sesion: cierra el socket y, si sigue en Autotune, vuelve a Idle. */
static void at_terminar(int64_t ahora, bool ok, const char *texto)
{
    taskENTER_CRITICAL(&s_at_mux);
    s_at.activa = false;
    s_at.fase = AT_FASE_LIBRE;
    taskEXIT_CRITICAL(&s_at_mux);
    autotune_cerrar();
    modo_t antes = s_modo;
    modo_t despues = s_modo;
    if (s_modo == MODO_AUTOTUNE) {
        despues = aplicar(ok ? EV_AUTOTUNE_FIN : EV_AUTOTUNE_FALLO, FALLA_NINGUNA, ahora);
    }
    sup_log(ahora, "autotune: %s: %s -> %s", texto, modos_nombre(antes), modos_nombre(despues));
}

/* Pasada de la trayectoria de excitacion en T_ctrl. */
static void at_correr(int64_t ahora)
{
    uint32_t seq = escribir_orden_autotune(s_at.escala, s_at.limite);
    s_prueba_activa = true;
    s_prueba_escalon = false;
    s_prueba_autotune = true;
    s_prueba_seq = seq;
    s_prueba_motor = s_at.pasada;
    s_prueba_fin_us = ahora + (int64_t)(motores_duracion_autotune_ms() + 100u) * 1000;
    at_fase(AT_FASE_CORRIENDO);
    sup_log(ahora,
            "autotune: pasada %d, trayectoria del banco (%.1f s, escala %.2f, potencia de -%d a +%d %%); PID Kp "
            "%.4f/%.4f/%.4f, Ki %.5f/%.5f/%.5f, Kd %.5f/%.5f/%.5f (R/L/B)",
            s_at.pasada, (double)motores_duracion_autotune_ms() / 1000.0, (double)s_at.escala, s_at.limite,
            s_at.limite, (double)s_kp[0], (double)s_kp[1],
            (double)s_kp[2], (double)s_ki[0], (double)s_ki[1], (double)s_ki[2], (double)s_kd[0], (double)s_kd[1],
            (double)s_kd[2]);
}

/* Termino una pasada en T_ctrl (lo llama cerrar_prueba). */
static void fin_de_pasada(int64_t ahora, uint8_t motivo)
{
    if (!s_at.activa) {
        return;
    }
    if (motivo != PM_FIN_TIEMPO) {
        char t[128];
        snprintf(t, sizeof(t), "la pasada %d se corto (%s)", s_at.pasada, motores_texto_fin(motivo));
        at_terminar(ahora, false, t);
        return;
    }
    motores_autotune_t a;
    motores_autotune(&a);
    sup_log(ahora, "autotune: pasada %d completa: %lu muestras (%.1f s) y %lu perdidas por buffer lleno; %s",
            s_at.pasada, (unsigned long)a.muestras, (double)a.muestras / 1000.0, (unsigned long)a.perdidas,
            s_at.solo_datos ? "se manda lo que falta y se cierra" : "se piden las ganancias (hasta 30 s)");
    at_fase(AT_FASE_PIDIENDO);
    autotune_fin_corrida(s_at.sesion);
}

/* CMD_AUTOTUNE: empieza una sesion desde Idle. */
static void pedir_autotune(const comando_t *c, int64_t ahora)
{
    const char *quien = (c->origen == ORIGEN_RED) ? "PC" : "consola";
    const float escala = c->f[0];
    /* Limite de la sesion (f[1]); 0 = el de siempre, 30 % (o el techo de
     * menuconfig si es menor). Nunca pasa del techo. */
    const int techo = motores_limite_autotune_pct();
    const int limite = (c->f[1] == 0.0f) ? (techo < AUTOTUNE_LIMITE_DEFECTO ? techo : AUTOTUNE_LIMITE_DEFECTO)
                                         : (int)c->f[1];
    const char *motivo = NULL;
    if (!motores_hay_robot()) {
        motivo = "sin robot: elija Striker 1 en menuconfig";
    } else if (!motores_listos()) {
        motivo = "los ESC no se configuraron (ver el arranque)";
    } else if (!encoders_ok()) {
        motivo = "sin encoders al dia";
    } else if (s_at.activa) {
        motivo = "ya hay una sesion en curso";
    } else if (s_modo != MODO_IDLE) {
        motivo = "solo desde idle";
    } else if (c->ip_servidor == 0) {
        motivo = "falta la IP del servidor";
    } else if (!(escala >= 0.1f && escala <= 1.0f)) {
        motivo = "escala fuera de rango (0.1 a 1)";
    } else if (!(c->f[1] == 0.0f || (c->f[1] == (float)limite && limite >= 10 && limite <= techo))) {
        motivo = "limite de potencia fuera de rango (10 al techo de menuconfig, entero)";
    }
    if (motivo != NULL) {
        sup_log(ahora, "%s pide autotune: rechazado (%s); sigue en %s", quien, motivo, modos_nombre(s_modo));
        responder(c, false, motivo);
        return;
    }
    ordenar(c, EV_CMD_AUTOTUNE, MODO_AUTOTUNE, false, "autotune", ahora);
    if (s_modo != MODO_AUTOTUNE) {
        return; /* las guardas no lo dejaron (ya quedo escrito) */
    }
    taskENTER_CRITICAL(&s_at_mux);
    s_at.activa = true;
    s_at.fase = AT_FASE_CONECTANDO;
    s_at.sesion++;
    s_at.pasada = 1;
    s_at.ip = c->ip_servidor;
    /* puerto: el que mando la PC (P6a) o el de menuconfig */
    s_at.puerto = (c->duracion_ms != 0) ? (uint16_t)c->duracion_ms : (uint16_t)CONFIG_STRIKER_AUTOTUNE_PUERTO;
    s_at.escala = escala;
    s_at.limite = limite;
    s_at.solo_datos = (c->arg == 1);
    taskEXIT_CRITICAL(&s_at_mux);
    char ip[16];
    ip_texto(s_at.ip, ip);
    autotune_conectar(s_at.sesion, s_at.ip, s_at.puerto, s_at.solo_datos);
    sup_log(ahora, "autotune: sesion %lu, conectando con %s:%u (%s)", (unsigned long)s_at.sesion, ip,
            (unsigned)s_at.puerto,
            s_at.solo_datos ? "solo datos: una pasada, sin pedir ganancias" : "dos pasadas e inferencia");
}

/* Aviso de T_autotune. Los de otra sesion se descartan. */
static void evento_autotune(const comando_t *c, int64_t ahora)
{
    if (!s_at.activa || c->seq != s_at.sesion) {
        return;
    }
    switch ((at_evento_t)c->arg) {
    case AT_EV_CONECTADO:
        if (s_at.fase == AT_FASE_CONECTANDO) {
            sup_log(ahora, "autotune: conectado con el servidor");
            at_correr(ahora);
        }
        break;
    case AT_EV_NO_CONECTO:
        at_terminar(ahora, false,
                    "no se pudo conectar (revise la IP, que el servidor este corriendo y el firewall de la PC)");
        break;
    case AT_EV_DATOS_LISTOS:
        at_terminar(ahora, true, "datos enviados; sesion terminada");
        break;
    case AT_EV_FALLO: {
        char t[96];
        snprintf(t, sizeof(t), "fallo (%s)", autotune_texto_error((uint8_t)c->valor));
        at_terminar(ahora, false, t);
        break;
    }
    case AT_EV_GANANCIAS: {
        at_respuesta_t r;
        if (!autotune_resultado(s_at.sesion, &r)) {
            at_terminar(ahora, false, "fallo (respuesta perdida)");
            break;
        }
        int rueda = -1;
        const bool ok = ganancias_seguras(&r, &rueda);
        sup_log(ahora,
                "autotune: respuesta %u del servidor (convergio %u): Kp %.4f/%.4f/%.4f, Ki %.5f/%.5f/%.5f, Kd "
                "%.5f/%.5f/%.5f (R/L/B)",
                (unsigned)r.iteracion, (unsigned)r.convergio, (double)r.kp[0], (double)r.kp[1], (double)r.kp[2],
                (double)r.ki[0], (double)r.ki[1], (double)r.ki[2], (double)r.kd[0], (double)r.kd[1], (double)r.kd[2]);
        if (ok) {
            for (int m = 0; m < 3; m++) {
                s_kp[m] = r.kp[m];
                s_ki[m] = r.ki[m];
                s_kd[m] = r.kd[m];
            }
            s_ver_ganancias++;
            s_fuente_ganancias = 2;
            publicar_ganancias();
            sup_log(ahora, "autotune: ganancias aplicadas (version %lu)", (unsigned long)s_ver_ganancias);
        } else {
            sup_log(ahora,
                    "autotune: ganancias rechazadas: la rueda %d sale del rango seguro (Kp %.1f a %.0f, Ki hasta "
                    "%.3f, Kd hasta %.3f); siguen las de antes",
                    rueda + 1, (double)KP_MIN[rueda], (double)KP_MAX[rueda], (double)KI_MAX[rueda],
                    (double)KD_MAX[rueda]);
        }
        taskENTER_CRITICAL(&s_at_mux);
        s_at.hay_resultado = true;
        s_at.aceptadas = ok;
        s_at.iteracion = r.iteracion;
        s_at.convergio = r.convergio;
        for (int m = 0; m < 3; m++) {
            s_at.kp[m] = r.kp[m];
            s_at.ki[m] = r.ki[m];
            s_at.kd[m] = r.kd[m];
        }
        taskEXIT_CRITICAL(&s_at_mux);
        if (r.convergio) {
            at_terminar(ahora, true, "terminado");
        } else if (s_at.pasada >= MAX_PASADAS_AUTOTUNE) {
            at_terminar(ahora, false, "el servidor no convergio en 4 pasadas");
        } else {
            s_at.pasada++;
            at_fase(AT_FASE_PAUSA);
            s_at_pausa_hasta_us = ahora + PAUSA_AUTOTUNE_US;
        }
        break;
    }
    }
}

/* Cada vuelta del lazo: la pausa entre pasadas y el modo sin sesion. */
static void revisar_autotune(int64_t ahora)
{
    if (s_at.activa && s_at.fase == AT_FASE_PAUSA && ahora >= s_at_pausa_hasta_us) {
        at_correr(ahora);
    }
    if (s_modo == MODO_AUTOTUNE && !s_at.activa) {
        /* "modo autotune" sin servidor: no hay nada que correr */
        modo_t despues = aplicar(EV_AUTOTUNE_FALLO, FALLA_NINGUNA, ahora);
        sup_log(ahora, "autotune sin servidor: use 'autotune <IP de la PC>'; autotune -> %s", modos_nombre(despues));
    }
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
    case CMD_MOTOR:
        probar_motor(c, ahora);
        break;
    case CMD_PRUEBA_VIGILANCIA:
        probar_vigilancia(c, ahora);
        break;
    case CMD_ESCALON:
        probar_escalon(c, ahora);
        break;
    case CMD_GANANCIAS:
        fijar_ganancias(c, ahora);
        break;
    case CMD_AUTOTUNE:
        pedir_autotune(c, ahora);
        break;
    case CMD_AUTOTUNE_EVENTO:
        if (c->origen == ORIGEN_AUTOTUNE) {
            evento_autotune(c, ahora);
        }
        break;
    case CMD_VEL:
        pedir_vel(c, ahora);
        break;
    case CMD_RUTA:
        pedir_ruta(c, ahora);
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

/* IMU (P4c): escribe cuando llega la primera muestra, cuando dejan de llegar
 * y cuando vuelven; en un modo que mueve el robot, 500 ms sin datos llevan a
 * Falla (sensores). */
static void revisar_imu(int64_t ahora)
{
    if (!imu_hay() || !imu_inicio_ok()) {
        return;
    }
    uint32_t edad = imu_edad_ms();
    if (edad < IMU_PERDIDA_MS) {
        if (!s_imu_respondia) {
            imu_estado_t e;
            imu_estado(&e);
            if (s_imu_alguna) {
                sup_log(ahora, "imu: la TM151 volvio a enviar datos (rumbo %.1f grados; reinicios de la TM151: %lu)",
                        (double)e.rumbo_gr, (unsigned long)e.reinicios);
            } else {
                sup_log(ahora, "imu: primera muestra de la TM151 a los %lu ms del arranque",
                        (unsigned long)e.primera_ms);
            }
        }
        s_imu_respondia = true;
        s_imu_alguna = true;
    } else if (s_imu_respondia) {
        imu_estado_t e;
        imu_estado(&e);
        sup_log(ahora, "imu: la TM151 no envia datos hace %lu ms (ultimo error: %s)", (unsigned long)edad,
                e.ultimo_error[0] ? e.ultimo_error : "ninguno");
        s_imu_respondia = false;
    }
    if (en_movimiento(s_modo) && edad >= IMU_FALLA_MS) {
        modo_t antes = s_modo;
        modo_t despues = aplicar(EV_FALLA_SENSORES, FALLA_SENSORES, ahora);
        if (edad == IMU_NUNCA) {
            sup_log(ahora, "IMU sin datos desde el arranque con el robot en movimiento: %s -> %s",
                    modos_nombre(antes), modos_nombre(despues));
        } else {
            sup_log(ahora, "IMU sin datos hace %lu ms con el robot en movimiento: %s -> %s", (unsigned long)edad,
                    modos_nombre(antes), modos_nombre(despues));
        }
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
    if (s_prueba_activa) {
        /* Despertar 2 ms despues del plazo de la orden de prueba, para avisar
         * enseguida que termino. */
        int64_t falta_us = s_prueba_fin_us + 2000 - esp_timer_get_time();
        TickType_t t_prueba = (falta_us <= 0) ? 0 : (TickType_t)((falta_us + 999) / 1000);
        if (t_prueba < espera) {
            espera = t_prueba;
        }
    }
    if (imu_hay() && imu_inicio_ok() && en_movimiento(s_modo)) {
        /* Despertar justo cuando la IMU cumpliria 500 ms sin responder. */
        uint32_t edad = imu_edad_ms();
        TickType_t t_imu = (edad >= IMU_FALLA_MS) ? 0 : pdMS_TO_TICKS(IMU_FALLA_MS - edad);
        if (t_imu < espera) {
            espera = t_imu;
        }
    }
    return espera;
}

void tarea_supervisor(void *arg)
{
    tarea_info_t *t = (tarea_info_t *)arg;
    xEventGroupWaitBits(eg_system, EG_INICIO_LISTO, pdFALSE, pdTRUE, portMAX_DELAY);

    /* Boot: revisar lo basico y pasar a Idle. T_ctrl ya configuro los ESC del
     * robot de menuconfig (solo pulsos de parada) o, sin robot, ninguno. */
    int64_t ahora = esp_timer_get_time();
    cambiar_modo(MODO_BOOT, ahora);
    bool motores_ok = motores_inicio_ok();
    if (!motores_hay_robot()) {
        sup_log(ahora, "robot: ninguno (menuconfig); ningun pin de motor configurado");
    } else if (motores_ok) {
        uint16_t parada = 0, adelante = 0;
        motores_anchos(0.0f, &parada, &adelante);
        sup_log(ahora, "robot: %s; ESC en parada (acelerador %u us, sentido %u us) y desarmados",
                motores_robot_nombre(), (unsigned)parada, (unsigned)adelante);
    } else {
        sup_log(ahora, "robot: %s; ERROR al configurar los ESC: %s", motores_robot_nombre(), motores_error());
    }
    /* Ganancias del PID: las guardadas en NVS (P5b) si hay; si no, las
     * iniciales de robot.cpp. Las del arranque no se vuelven a escribir. */
    uint8_t fuente_nvs = 0;
    const bool de_nvs = motores_hay_robot() && almacen_cargar_ganancias(s_kp, s_ki, s_kd, &fuente_nvs);
    if (de_nvs) {
        s_ver_ganancias++;
        s_fuente_ganancias = fuente_nvs;
        publicar_ganancias();
    } else {
        ganancias_iniciales();
    }
    almacen_marcar_guardada(s_ver_ganancias);
    if (motores_hay_robot()) {
        static const char *const FUENTE[] = {"iniciales", "de la consola", "del autotuning", "del banco"};
        sup_log(ahora,
                "PID: ganancias %s%s (R, L, B): Kp %.4f/%.4f/%.4f, Ki %.5f/%.5f/%.5f, Kd %.5f/%.5f/%.5f",
                de_nvs ? "guardadas en NVS, " : "iniciales", de_nvs ? FUENTE[s_fuente_ganancias & 3] : "",
                (double)s_kp[0], (double)s_kp[1], (double)s_kp[2], (double)s_ki[0], (double)s_ki[1],
                (double)s_ki[2], (double)s_kd[0], (double)s_kd[1], (double)s_kd[2]);
    }
    /* Encoders y vigilante del ULP (P4b). Si el ULP no arranca, el robot
     * igual pasa a Idle, pero sin sensores (solo calibracion). */
    const ulp_enc_previo_t *pv = encoders_previo();
    if (pv->reinicio_por_vigilante) {
        sup_log(ahora,
                "el arranque anterior lo termino el vigilante del ULP: aviso a las %lu rondas sin latido (%.1f ms) y "
                "reinicio a las %lu (%.1f ms); motivo del reinicio: %s",
                (unsigned long)pv->rondas_aviso, (double)pv->rondas_aviso * pv->ronda_us / 1000.0,
                (unsigned long)pv->rondas_reinicio, (double)pv->rondas_reinicio * pv->ronda_us / 1000.0,
                nombre_reinicio(esp_reset_reason()));
    }
    if (!encoders_hay()) {
        sup_log(ahora, "encoders: sin robot, el ULP no arranca y no se toca el ADC");
    } else if (!encoders_inicio_ok()) {
        sup_log(ahora, "encoders: ERROR al arrancar el ULP: %s (sin sensores: solo modo calibracion)",
                encoders_error());
    } else {
        /* Reloj del ULP contra el de la CPU: dos marcas a 200 ms. */
        encoders_calibrar();
        vTaskDelay(pdMS_TO_TICKS(200));
        bool cal = encoders_calibrar();
        ulp_enc_diag_t d;
        ulp_enc_diag(&d);
        ahora = esp_timer_get_time();
        sup_log(ahora,
                "encoders: ULP en marcha (ADC1, canales %d, %d y %d); reloj %.2f MHz%s; ronda de %lu us; "
                "3 conversiones en %.1f us; programa de %lu B",
                encoders_canal(0), encoders_canal(1), encoders_canal(2), (double)d.mhz, cal ? "" : " (sin calibrar)",
                (unsigned long)d.ronda_us, (double)d.conv_max / (double)d.mhz,
                (unsigned long)encoders_tam_programa());
    }
    s_proxima_cal_us = esp_timer_get_time() + CALIBRAR_ULP_US;
    /* IMU (P4c). T_imu ya lee la TM151 desde que arrancaron las tareas; si no
     * llegan datos, el robot igual pasa a Idle, pero no a los modos que lo
     * mueven (guarda de sensores). */
    if (!imu_hay()) {
        sup_log(ahora, "imu: sin robot, no se toca la UART");
    } else if (!imu_inicio_ok()) {
        sup_log(ahora, "imu: ERROR al abrir la UART: %s (sin IMU: solo modo calibracion)", imu_error());
    } else {
        for (int i = 0; i < IMU_ESPERA_ARRANQUE_MS / 10 && imu_edad_ms() == IMU_NUNCA; i++) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        imu_estado_t ie;
        imu_estado(&ie);
        ahora = esp_timer_get_time();
        if (ie.hay_muestra) {
            sup_log(ahora,
                    "imu: TM151 en UART%d (TX %d, RX %d, %lu baudios) envia muestras crudas; rumbo por el giroscopio "
                    "(sesgo: se mide con el robot quieto); T_imu cada %lu ms",
                    ie.puerto, ie.tx, ie.rx, (unsigned long)ie.baudios, (unsigned long)ie.periodo_ms);
            s_imu_respondia = true;
            s_imu_alguna = true;
        } else {
            sup_log(ahora,
                    "imu: TM151 en UART%d (TX %d, RX %d, %lu baudios) SIN DATOS en %d ms (%lu pedidos; %s); sin IMU "
                    "no se pasa a teleop, ruta ni autotune",
                    ie.puerto, ie.tx, ie.rx, (unsigned long)ie.baudios, IMU_ESPERA_ARRANQUE_MS,
                    (unsigned long)ie.pedidos, ie.ultimo_error[0] ? ie.ultimo_error : "sin error");
        }
    }
    bool init_ok = primitivas_listas() && esp_psram_is_initialized() && motores_ok;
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
        if (avisos & AVISO_VIGILANTE) {
            atender_vigilante(ahora);
        }
        if (avisos & (AVISO_ULP | AVISO_ULP_TRAP)) {
            modo_t antes = s_modo;
            modo_t despues = aplicar(EV_ULP_PERDIDO, FALLA_ULP, ahora);
            sup_log(ahora, "ULP: %s; sin encoders: %s -> %s",
                    (avisos & AVISO_ULP_TRAP) ? "su programa fallo (trap)" : "dejo de publicar rondas 2 ms",
                    modos_nombre(antes), modos_nombre(despues));
        }
        revisar_enlace(esp_timer_get_time());
        revisar_imu(esp_timer_get_time());
        revisar_prueba(esp_timer_get_time());
        revisar_ruta(esp_timer_get_time());
        revisar_medida(esp_timer_get_time());
        revisar_escalon(esp_timer_get_time());
        revisar_guardado(esp_timer_get_time());
        revisar_prueba_vigilancia(esp_timer_get_time());
        revisar_autotune(esp_timer_get_time());
        if (encoders_hay() && esp_timer_get_time() >= s_proxima_cal_us) {
            encoders_calibrar(); /* reloj del ULP, cada 10 s */
            s_proxima_cal_us += CALIBRAR_ULP_US;
        }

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

void IRAM_ATTR supervisor_avisar_ulp(void)
{
    if (s_tarea != NULL) {
        xTaskNotify(s_tarea, AVISO_ULP, eSetBits);
    }
}

void IRAM_ATTR supervisor_avisar_vigilante_isr(void)
{
    if (s_tarea != NULL) {
        BaseType_t despertar = pdFALSE;
        xTaskNotifyFromISR(s_tarea, AVISO_VIGILANTE, eSetBits, &despertar);
        if (despertar == pdTRUE) {
            portYIELD_FROM_ISR();
        }
    }
}

void IRAM_ATTR supervisor_avisar_ulp_isr(void)
{
    if (s_tarea != NULL) {
        BaseType_t despertar = pdFALSE;
        xTaskNotifyFromISR(s_tarea, AVISO_ULP_TRAP, eSetBits, &despertar);
        if (despertar == pdTRUE) {
            portYIELD_FROM_ISR();
        }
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

void supervisor_autotune(supervisor_autotune_t *a)
{
    taskENTER_CRITICAL(&s_at_mux);
    *a = s_at;
    taskEXIT_CRITICAL(&s_at_mux);
}
