/*
 * Striker v3 - primitivas de FreeRTOS entre tareas (Entrega 1, tabla de la
 * seccion 3.4 de 03_freertos_tiempo_real.md).
 *
 * Todas se crean de forma estatica al arrancar, en memoria interna (DRAM),
 * porque varias cruzan de nucleo. Los nombres son los de la tabla.
 */
#pragma once

#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/message_buffer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* eg_system: barrera de arranque y estado del sistema. */
#define EG_INICIO_LISTO    (1u << 0) /* INIT_DONE: todas las tareas lo esperan */
#define EG_WIFI_ARRIBA     (1u << 1) /* WIFI_UP: conectado y con IP */
#define EG_ULP_LISTO       (1u << 2) /* ULP_READY (P4b) */
#define EG_SENSORES_LISTOS (1u << 3) /* SENSORS_READY (P4b y P4c) */

/* eg_mode: un bit por modo (modo_t de modos.h), mas ARMADO y NVS_OCUPADA. */
#define EG_MODO(m)     (1u << (m))
#define EG_MODOS_TODOS 0x7Fu
#define EG_ARMADO      (1u << 8)
#define EG_NVS_OCUPADA (1u << 9)

/* Buzones: cola de 1 elemento con xQueueOverwrite / xQueuePeek. */
extern QueueHandle_t mb_wheel_sp;    /* T_nav -> T_ctrl: consigna_ruedas_t */
extern QueueHandle_t mb_wheel_state; /* T_ctrl -> T_nav: estado_ruedas_t */
extern QueueHandle_t mb_imu;         /* T_imu -> T_nav: striker::ImuSample */
extern QueueHandle_t mb_range;       /* T_range -> T_nav: striker::RangeSample */
extern QueueHandle_t mb_ctrl_cmd;    /* T_supervisor -> T_nav: orden_ctrl_t */
extern QueueHandle_t mb_gains;       /* T_supervisor -> T_ctrl: striker::WheelGains */
extern QueueHandle_t mb_nav_status;  /* T_nav -> T_supervisor: estado_nav_t */
extern QueueHandle_t mb_ruta;        /* T_supervisor -> T_nav: striker::RouteSpec (P6b) */
extern QueueHandle_t mb_imu_cal;     /* T_imu -> T_supervisor: cal_imu_t */
extern QueueHandle_t mb_motor_test;  /* T_supervisor -> T_ctrl: orden_motor_t (P4a) */

/* Colas. */
extern QueueHandle_t q_route;   /* T_supervisor -> T_nav: striker::RouteSpec, 1 elemento */
extern QueueHandle_t q_cmd;     /* T_net y consola -> T_supervisor: comando_t, 8 elementos */
extern QueueHandle_t q_storage; /* T_supervisor -> T_storage: pedido_nvs_t, 4 elementos */

/* Buffers de un escritor y un lector. */
extern StreamBufferHandle_t sb_autotune;     /* T_ctrl -> T_autotune: muestras de 64 B, 16 KB */
extern MessageBufferHandle_t mbuf_telemetry; /* T_nav -> T_telemetry: trama_tel_t, 4 KB */

/* Grupos de eventos. */
extern EventGroupHandle_t eg_mode;
extern EventGroupHandle_t eg_system;

/* Mutex con herencia de prioridad de ParamStore (solo tareas del Core 0). */
extern SemaphoreHandle_t mx_params;

/* Crea todas las primitivas. Se llama una vez, antes de crear las tareas. */
void primitivas_crear(void);

/* true si todas quedaron creadas (lo revisa T_supervisor en Boot). */
bool primitivas_listas(void);

/* Tabla con cada primitiva, quien la usa y cuanto tiene (comando "colas"). */
void primitivas_imprimir(void);

#ifdef __cplusplus
}
#endif
