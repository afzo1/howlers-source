/*
 * Striker v3 - tareas de FreeRTOS (Entrega 1, seccion 3: nucleos, prioridades
 * y periodos). Todas se crean de forma estatica y fijadas a su nucleo.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "medicion.h"

typedef struct {
    const char *nombre;
    BaseType_t nucleo;
    UBaseType_t prioridad;
    uint32_t periodo_ms; /* 0 = la activan eventos */
    uint32_t desfase_ms;
    uint32_t pila;       /* bytes */
    medidor_t ejec;      /* ciclos de CPU de cada activacion */
    medidor_t resp;      /* us desde la liberacion hasta terminar */
    TaskHandle_t handle;
} tarea_info_t;

/* Crea las primitivas y todas las tareas. T_ctrl se crea al final: arranca
 * el gptimer y libera a las demas (barrera EG_INICIO_LISTO). */
void tareas_crear(void);

/* Tabla de tareas (para la consola). */
int tareas_cantidad(void);
tarea_info_t *tareas_info(int i);

/* Instante (us de esp_timer) del tick 0 de FreeRTOS: para saber cuando se
 * libera cada tarea periodica. */
int64_t tareas_origen_us(void);

/* Milisegundos desde que arranco T_ctrl, contados por el propio lazo
 * (activaciones + perdidas). Es la base de tiempo del comando "perdidas". */
uint32_t tareas_ms_ctrl(void);

/* Imprime cada 10 s el numero de activaciones de T_ctrl (comando "conteo"). */
extern volatile bool g_conteo_activo;

/* Registro de las ultimas activaciones perdidas (lo escribe T_ctrl). */
#define REG_PERDIDAS 16
typedef struct {
    uint32_t ms;      /* tareas_ms_ctrl() en ese momento */
    uint16_t cuantas; /* activaciones perdidas de una vez (0 = el gptimer no llego en 2 ms) */
    uint8_t armado;   /* motores armados en ese momento */
    uint8_t reservado;
} reg_perdida_t;
extern reg_perdida_t g_reg_perdidas[REG_PERDIDAS];
extern volatile uint32_t g_reg_perdidas_n; /* total escrito; el ultimo esta en (n - 1) % REG_PERDIDAS */

/* Comando "prueba_perdidas": T_ctrl se detiene una vez lo justo para perder
 * esa cantidad de activaciones (1 a 5). Solo P3b, sin motores. */
extern volatile uint32_t g_prueba_perdidas;

/* Tramas de telemetria que no cupieron en mbuf_telemetry (las cuenta T_nav). */
extern volatile uint32_t g_tel_sin_espacio;
