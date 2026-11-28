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

#define PERIODO_SUP_MS     20     /* ciclo de T_supervisor (Entrega 1) */
#define LATIDO_ESPERADO_MS 100    /* la PC envia un latido cada 100 ms */
#define PLAZO_ENLACE_US    300000 /* sin latido durante 300 ms -> LinkTimeout */

/* Bits de las notificaciones que recibe T_supervisor. */
#define AVISO_COMANDO  (1u << 0) /* hay algo nuevo en q_cmd */
#define AVISO_DESBORDE (1u << 1) /* T_ctrl perdio 3 activaciones seguidas con motores armados */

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
    bool sim_sensores;  /* solo P3b: sensores simulados (se quita en P4b/P4c) */
    bool sim_estimador; /* solo P3b: estimador simulado (se quita en P6b) */
    uint16_t latido_ms;
    uint16_t plazo_enlace_ms;
    uint16_t periodo_sup_ms;
} parametros_t;

/* Cuerpo de T_supervisor; arg = su tarea_info_t (para medir sus tiempos). */
void tarea_supervisor(void *arg);

/* tareas.c la llama al crear T_supervisor, antes de crear T_ctrl. */
void supervisor_usar_tarea(TaskHandle_t tarea);

/* Encola un comando y despierta a T_supervisor. No espera: false si la
 * cola esta llena. */
bool supervisor_enviar(const comando_t *c);

/* Aviso de T_ctrl (en IRAM, no bloquea). */
void supervisor_avisar_desborde(void);

/* Copias para la consola. */
void supervisor_estado(sup_estado_t *e);
bool supervisor_params(parametros_t *p);

/* Nombre corto de una falla: "", arranque, sensores, desborde_ctrl, ulp, bateria. */
const char *supervisor_nombre_falla(falla_t f);
