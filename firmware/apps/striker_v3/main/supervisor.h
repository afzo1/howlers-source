/*
 * Striker v3 - T_supervisor: maquina de modos, enlace con la PC y fallas.
 *
 * Es el unico dueno del modo. Recibe ordenes y latidos por la cola q_cmd y
 * avisos directos (notificaciones) de T_ctrl; publica el modo en eg_mode y
 * en el buzon mb_ctrl_cmd.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mensajes.h"
#include "modos.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PERIODO_SUP_MS     20     /* ciclo de T_supervisor (Entrega 1) */
#define LATIDO_ESPERADO_MS 100    /* la PC envia un latido cada 100 ms */
#define PLAZO_ENLACE_US    300000 /* sin latido durante 300 ms -> LinkTimeout */

/* Bits de las notificaciones que recibe T_supervisor. */
#define AVISO_COMANDO   (1u << 0) /* hay algo nuevo en q_cmd */
#define AVISO_DESBORDE  (1u << 1) /* T_ctrl perdio 3 activaciones seguidas con motores armados */
#define AVISO_VIGILANTE (1u << 2) /* el ULP no vio el latido de T_ctrl en 60 ms (motores armados) */
#define AVISO_ULP       (1u << 3) /* el ULP dejo de publicar rondas 2 ms (lo ve T_ctrl) */
#define AVISO_ULP_TRAP  (1u << 4) /* el programa del ULP fallo (interrupcion de trap) */

/* Copia del estado para la consola. */
typedef struct {
    modo_t modo;
    falla_t falla;
    guardas_t guardas;
    bool hay_latido;          /* llego al menos un latido desde el arranque */
    uint32_t seq_latido;      /* seq del ultimo latido */
    int64_t t_latido_us;      /* llegada del ultimo latido (esp_timer_get_time) */
    uint32_t enlaces_perdidos;
    uint32_t retraso_min_us;  /* desde el ultimo latido hasta detectar la perdida */
    uint32_t retraso_max_us;
    uint32_t retraso_ultimo_us;
    uint32_t transiciones;
} sup_estado_t;

/* ParamStore en RAM (P3b): lo protege el mutex mx_params. Sin NVS todavia. */
typedef struct {
    bool sim_sensores;  /* sensores simulados; con robot, solo la IMU (se quita en P4c) */
    bool sim_estimador; /* solo P3b: estimador simulado (se quita en P6b) */
    uint16_t latido_ms;
    uint16_t plazo_enlace_ms;
    uint16_t periodo_sup_ms;
    float kp[3], ki[3], kd[3];  /* P5a: ganancias del PID de cada rueda (R, L, B) */
    uint32_t version_ganancias;
    uint8_t fuente_ganancias;   /* 0 = iniciales, 1 = consola, 2 = autotuning (P5b), 3 = banco */
} parametros_t;

/* Cuerpo de T_supervisor; arg = su tarea_info_t (para medir sus tiempos). */
void tarea_supervisor(void *arg);

/* tareas.c la llama al crear T_supervisor, antes de crear T_ctrl. */
void supervisor_usar_tarea(TaskHandle_t tarea);

/* Encola un comando y despierta a T_supervisor. No espera: false si la
 * cola esta llena. */
bool supervisor_enviar(const comando_t *c);

/* Avisos de T_ctrl (en IRAM, no bloquean). */
void supervisor_avisar_desborde(void);
void supervisor_avisar_ulp(void);
/* Avisos desde la interrupcion del ULP (Core 0, en IRAM). */
void supervisor_avisar_vigilante_isr(void);
void supervisor_avisar_ulp_isr(void);

/* Copias para la consola. */
void supervisor_estado(sup_estado_t *e);
bool supervisor_params(parametros_t *p);

/* Sesion de autotuning (P5b). */
typedef enum {
    AT_FASE_LIBRE = 0,
    AT_FASE_CONECTANDO,
    AT_FASE_CORRIENDO,
    AT_FASE_PIDIENDO, /* esperando la respuesta (o mandando los datos que quedan) */
    AT_FASE_PAUSA,    /* 500 ms entre pasadas */
} at_fase_t;

typedef struct {
    bool activa;
    uint8_t fase;   /* at_fase_t */
    bool solo_datos;
    uint8_t pasada; /* 1 o 2 */
    uint32_t sesion;
    uint32_t ip;    /* del servidor, en el orden de la red */
    uint16_t puerto;
    float escala;
    int limite;     /* potencia maxima de la sesion, % (P5b, segunda parte) */
    bool hay_resultado; /* ultima respuesta del servidor */
    bool aceptadas;
    uint8_t iteracion;
    uint8_t convergio;
    float kp[3], ki[3], kd[3];
} supervisor_autotune_t;

void supervisor_autotune(supervisor_autotune_t *a);

/* Nombre corto de una falla: "", arranque, sensores, desborde_ctrl, ulp, bateria. */
const char *supervisor_nombre_falla(falla_t f);

#ifdef __cplusplus
}
#endif
