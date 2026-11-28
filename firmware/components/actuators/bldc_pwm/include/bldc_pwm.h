/*
 * bldc_pwm (driver canonico de Striker v3): modelo de pulsos de los ESC.
 *
 * Cada ESC recibe dos pulsos por periodo: el de acelerador, cuyo ancho dice la
 * potencia, y el de sentido, que vale uno de dos anchos fijos (adelante o
 * atras). Este archivo solo convierte un porcentaje en esos anchos, en
 * microsegundos; no toca el hardware (eso lo hace striker_hal) y no decide
 * nada por su cuenta: todos los numeros salen de RobotConfig::esc_pulse
 * (docs/striker_v3/02_arquitectura_capas.md, 2.4.4).
 *
 * Con paso_us = 20 reproduce exactamente el driver viejo de Striker 1
 * (components/actuators/bldc_pwm/v1_striker1/bldc_pwm.c, bldc_set_duty), que
 * tambien usan el banco de autotuning y striker_hw_test:
 *     ancho = parada + paso * floor(pct * niveles / 100),  niveles = (maximo - parada) / paso
 *     S1: 700 + 20 * floor(0,85 * pct)  ->  10 % = 860 us, 20 % = 1040 us, 30 % = 1200 us.
 *
 * C puro y sin ESP-IDF: se prueba en la PC (striker_v3/test/test_bldc.c).
 * Las funciones son static inline para que queden dentro de quien las llama
 * (en el lazo de T_ctrl, en IRAM).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t parada_us;   /* acelerador con el motor detenido (0 %) */
    uint16_t maximo_us;   /* acelerador al 100 % */
    uint16_t paso_us;     /* resolucion del ancho (1 o mas) */
    uint16_t adelante_us; /* pulso de sentido para avanzar */
    uint16_t atras_us;    /* pulso de sentido para retroceder */
} bldc_modelo_t;

/* true si el modelo tiene sentido para un periodo dado: paso de al menos
 * 1 us, parada menor que maximo y todos los anchos dentro del periodo. */
static inline bool bldc_modelo_valido(const bldc_modelo_t *m, uint32_t periodo_us)
{
    return m != NULL && m->paso_us >= 1 && m->parada_us > 0 && m->parada_us < m->maximo_us &&
           m->maximo_us < periodo_us && m->adelante_us > 0 && m->adelante_us < periodo_us && m->atras_us > 0 &&
           m->atras_us < periodo_us && m->adelante_us != m->atras_us;
}

/* Ancho del acelerador para una potencia de 0 a 100 %. Lo que no sea un numero
 * mayor que 0 (negativo, cero o NaN) da el pulso de parada; lo que pase de
 * 100 se queda en 100. El llamador ya aplico el limite del robot. */
static inline uint16_t bldc_ancho_acelerador_us(const bldc_modelo_t *m, float pct)
{
    if (!(pct > 0.0f)) {
        return m->parada_us;
    }
    if (pct > 100.0f) {
        pct = 100.0f;
    }
    const uint32_t niveles = (uint32_t)(m->maximo_us - m->parada_us) / m->paso_us;
    /* Mismo orden de operaciones que el driver viejo: primero pct * niveles y
     * despues / 100, en float; la conversion a entero trunca (floor, pct > 0). */
    uint32_t n = (uint32_t)(pct * (float)niveles / 100.0f);
    if (n > niveles) {
        n = niveles;
    }
    return (uint16_t)(m->parada_us + n * m->paso_us);
}

/* Ancho del pulso de sentido. */
static inline uint16_t bldc_ancho_sentido_us(const bldc_modelo_t *m, bool atras)
{
    return atras ? m->atras_us : m->adelante_us;
}

#ifdef __cplusplus
}
#endif
