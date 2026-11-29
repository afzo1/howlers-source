/*
 * Striker v3 - parametros en la flash (NVS), P5b segunda parte.
 *
 * Usa la particion "nvs_striker" (64 KB, particiones_v3.csv), aparte de la
 * "nvs" del WiFi. Por ahora guarda las ganancias del PID de cada rueda. Quien
 * llama que:
 *   app_main:     almacen_iniciar(), antes de crear las tareas.
 *   T_supervisor: almacen_cargar_ganancias() al arrancar; en Idle, con los
 *                 motores desarmados y las ganancias quietas 2 s,
 *                 almacen_pedir_guardar_ganancias() (q_storage).
 *   T_storage:    almacen_tarea(): escribe en la flash (solo esa tarea).
 *   Consola:      almacen_estado().
 *
 * Escribir en la flash no detiene el Core 1 en esta configuracion (codigo y
 * datos de solo lectura en la PSRAM), pero igual se hace solo en Idle, con
 * los motores desarmados, como pide el contrato (striker/storage.hpp).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Abre la particion; si viene sin formato o de otra version de NVS, la borra y
 * la crea (solo "nvs_striker"). false si no quedo lista: el robot sigue, sin
 * guardar nada. */
bool almacen_iniciar(void);

/* Ganancias guardadas, si hay y estan en el rango de motores_ganancias_validas.
 * fuente: la que tenian al guardarse (0 = iniciales, 1 = consola, 2 =
 * autotuning, 3 = banco). */
bool almacen_cargar_ganancias(float kp[3], float ki[3], float kd[3], uint8_t *fuente);

/* T_supervisor: pide a T_storage guardar las ganancias de ParamStore que
 * tienen esa version. false si la cola esta llena. */
bool almacen_pedir_guardar_ganancias(uint32_t version);

/* T_supervisor al arrancar: esa version ya esta en la flash (o son las de
 * siempre), asi que no hay que escribirla. */
void almacen_marcar_guardada(uint32_t version);

/* Version de las ganancias que ya esta en la flash, y la ultima que fallo. */
uint32_t almacen_version_guardada(void);
uint32_t almacen_version_fallida(void);

typedef struct {
    bool lista;                /* particion abierta */
    uint32_t version_guardada; /* de las ganancias */
    uint32_t escrituras;       /* correctas desde el arranque */
    uint32_t fallas;
    int64_t ultima_us;         /* esp_timer de la ultima escritura correcta (0 = ninguna) */
    uint32_t ultima_duracion_us;
    const char *ultimo_error;  /* "" si ninguno */
} almacen_estado_t;

void almacen_estado(almacen_estado_t *e);

/* Cuerpo de T_storage (prioridad 3, Core 0). */
void almacen_tarea(void *arg);

#ifdef __cplusplus
}
#endif
