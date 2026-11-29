/*
 * Striker v3 - metricas de un escalon de velocidad de una rueda (P5a).
 *
 * Calcula, sobre lo que registro T_ctrl (la medida que vio el PID y su
 * salida, una muestra por ms desde que empezo el escalon), lo que pide el
 * plan 5.1: sobrepaso, error en estado estable y tiempo de subida, ademas del
 * tiempo de establecimiento, el ruido y cuanto tiempo la salida estuvo en el
 * limite. Separada del hardware para probarla en la PC (test/test_escalon.c).
 *
 * Definiciones (todo en el sentido de la consigna r, asi que sirven igual
 * para una consigna negativa):
 *  - final: media de la medida en el ultimo 20 % del registro.
 *  - error final: 100 (r - final) / r, con signo (positivo = se queda corta).
 *  - subida: desde que la medida cruza el 10 % de r hasta que cruza el 90 %.
 *  - sobrepaso: 100 (pico - r) / r si el pico pasa de r; si no, 0.
 *  - establecimiento: desde el inicio hasta que la medida entra para siempre
 *    en la banda de r +- 5 %.
 *  - ruido: desviacion estandar de la medida en el ultimo 20 %.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Criterios del plan 5.1. */
#define ESCALON_SOBREPASO_MAX_PCT 20.0f
#define ESCALON_ERROR_MAX_PCT 5.0f
#define ESCALON_SUBIDA_MAX_MS 300
/* Banda del tiempo de establecimiento. */
#define ESCALON_BANDA_PCT 5.0f
/* Muestras minimas para calcular (el ultimo 20 % debe tener al menos 100). */
#define ESCALON_MIN_MUESTRAS 500

typedef struct {
    uint32_t n;               /* muestras usadas (ms) */
    float consigna;           /* rad/s */
    float final;              /* rad/s */
    float error_final_pct;    /* con signo */
    int32_t t10_ms;           /* -1 = no llego al 10 % */
    int32_t t90_ms;           /* -1 = no llego al 90 % */
    int32_t subida_ms;        /* -1 = no llego al 90 % */
    float pico;               /* rad/s, con el signo de la consigna */
    int32_t t_pico_ms;
    float sobrepaso_pct;
    int32_t establecimiento_ms; /* -1 = al final seguia fuera de la banda */
    float ruido;              /* rad/s */
    float salida_max;         /* |salida| maxima, % */
    float salida_final;       /* media del ultimo 20 %, %, con signo */
    uint32_t saturada_ms;     /* ms con |salida| en el limite */
} escalon_metricas_t;

/* medida y salida: n muestras en unidades de 'escala' (por ejemplo 0,01
 * rad/s y 0,01 %). limite: |salida| maxima permitida (%). Devuelve false si
 * hay menos de ESCALON_MIN_MUESTRAS, la consigna es 0 o algun puntero es NULL. */
bool escalon_metricas(const int16_t *medida, const int16_t *salida, uint32_t n, float escala, float consigna,
                      float limite, escalon_metricas_t *m);

/* Cumple cada criterio del plan 5.1? */
bool escalon_cumple_sobrepaso(const escalon_metricas_t *m);
bool escalon_cumple_error(const escalon_metricas_t *m);
bool escalon_cumple_subida(const escalon_metricas_t *m);

#ifdef __cplusplus
}
#endif
