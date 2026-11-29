/*
 * Striker v3 - metricas de un escalon de velocidad (P5a). Ver escalon.h.
 * La llama T_supervisor cuando termina el escalon (fuera del lazo de T_ctrl).
 */
#include "escalon.h"

#include <math.h>
#include <stddef.h>

bool escalon_metricas(const int16_t *medida, const int16_t *salida, uint32_t n, float escala, float consigna,
                      float limite, escalon_metricas_t *m)
{
    if (medida == NULL || salida == NULL || m == NULL || n < ESCALON_MIN_MUESTRAS || consigna == 0.0f ||
        !(escala > 0.0f)) {
        return false;
    }
    /* Todo se calcula en el sentido de la consigna: s = +1 o -1. */
    const float s = (consigna > 0.0f) ? 1.0f : -1.0f;
    const float r = s * consigna; /* > 0 */
    const uint32_t cola = n - n / 5; /* primer indice del ultimo 20 % */
    const float banda = r * (ESCALON_BANDA_PCT / 100.0f);
    const float lim = fabsf(limite) - 0.005f; /* media centesima de margen por el redondeo */

    m->n = n;
    m->consigna = consigna;
    m->t10_ms = -1;
    m->t90_ms = -1;
    m->t_pico_ms = 0;
    m->establecimiento_ms = 0;
    m->salida_max = 0.0f;
    m->saturada_ms = 0;

    float pico = -INFINITY;
    float suma_y = 0.0f;
    float suma_u = 0.0f;
    int32_t ultimo_fuera = -1;
    for (uint32_t i = 0; i < n; i++) {
        const float y = s * (float)medida[i] * escala;
        const float u = (float)salida[i] * escala;
        if (m->t10_ms < 0 && y >= 0.1f * r) {
            m->t10_ms = (int32_t)i;
        }
        if (m->t90_ms < 0 && y >= 0.9f * r) {
            m->t90_ms = (int32_t)i;
        }
        if (y > pico) {
            pico = y;
            m->t_pico_ms = (int32_t)i;
        }
        if (fabsf(y - r) > banda) {
            ultimo_fuera = (int32_t)i;
        }
        const float au = fabsf(u);
        if (au > m->salida_max) {
            m->salida_max = au;
        }
        if (au >= lim) {
            m->saturada_ms++;
        }
        if (i >= cola) {
            suma_y += y;
            suma_u += u;
        }
    }
    /* Dos pasadas para la varianza: sin la resta de dos numeros grandes. */
    const float k = (float)(n - cola);
    const float media = suma_y / k;
    float suma_d2 = 0.0f;
    for (uint32_t i = cola; i < n; i++) {
        const float d = s * (float)medida[i] * escala - media;
        suma_d2 += d * d;
    }
    m->final = s * media;
    m->error_final_pct = 100.0f * (r - media) / r;
    m->subida_ms = (m->t10_ms >= 0 && m->t90_ms >= 0) ? (m->t90_ms - m->t10_ms) : -1;
    m->pico = s * pico;
    m->sobrepaso_pct = (pico > r) ? 100.0f * (pico - r) / r : 0.0f;
    if (ultimo_fuera == (int32_t)(n - 1)) {
        m->establecimiento_ms = -1;
    } else {
        m->establecimiento_ms = ultimo_fuera + 1;
    }
    m->ruido = sqrtf(suma_d2 / k);
    m->salida_final = suma_u / k;
    return true;
}

bool escalon_cumple_sobrepaso(const escalon_metricas_t *m)
{
    return m->sobrepaso_pct < ESCALON_SOBREPASO_MAX_PCT;
}

bool escalon_cumple_error(const escalon_metricas_t *m)
{
    return fabsf(m->error_final_pct) < ESCALON_ERROR_MAX_PCT;
}

bool escalon_cumple_subida(const escalon_metricas_t *m)
{
    return m->subida_ms >= 0 && m->subida_ms < ESCALON_SUBIDA_MAX_MS;
}
