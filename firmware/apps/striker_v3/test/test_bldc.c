/*
 * Pruebas en la PC del modelo de pulsos de los ESC (bldc_pwm.h, P4a).
 *
 * 1. Con el modelo de Striker 1 (paso de 20 us) da exactamente lo mismo que
 *    striker_hw_test (robot_throttle_pulse_us) y que el driver viejo
 *    (bldc_pwm v1: (uint8_t)(duty * 85 / 100) + 35 milesimas de 20 ms) para
 *    0 a 100 %, y los valores de la tabla del plan (860, 1040, 1200, 2400 us).
 * 2. Con el modelo de Striker 2 tambien coincide con striker_hw_test.
 * 3. Saturacion, cero, negativos y NaN dan parada o 100 %; nunca un ancho
 *    fuera del rango.
 * 4. Con paso de 1 us el ancho crece de a 17 us por punto y nunca baja.
 * 5. bldc_modelo_valido rechaza modelos absurdos.
 */
#include <math.h>
#include <stdio.h>

#include "bldc_pwm.h"

static int g_fallas = 0;

#define REVISAR(c)                                                    \
    do {                                                              \
        if (!(c)) {                                                   \
            printf("FALLA %s:%d: %s\n", __FILE__, __LINE__, #c);      \
            g_fallas++;                                               \
        }                                                             \
    } while (0)

/* striker_hw_test, robot_config.c: robot_throttle_pulse_us() */
static int hw_test_s1(int pct)
{
    int mapped = (int)((float)pct * 85.0f / 100.0f) + 35;
    return 20 * mapped;
}

static int hw_test_s2(int pct)
{
    int mapped = (int)((float)pct * 70.0f / 100.0f + 50.0f);
    return 20 * mapped;
}

/* components/actuators/bldc_pwm/v1_striker1/bldc_pwm.c: bldc_set_duty() con
 * MIN_PWM_CAL = 35 y MAX_PWM_CAL = 120, periodo de 20 000 ticks de 1 us. */
static int driver_viejo_s1(int duty)
{
    unsigned mapped = (unsigned char)((float)duty * (float)(120 - 35) / (float)100) + 35;
    return (int)(20000u * mapped / 1000u);
}

int main(void)
{
    const bldc_modelo_t s1 = {.parada_us = 700, .maximo_us = 2400, .paso_us = 20, .adelante_us = 860, .atras_us = 2220};
    const bldc_modelo_t s2 = {.parada_us = 1000, .maximo_us = 2400, .paso_us = 20, .adelante_us = 1980, .atras_us = 1420};
    const bldc_modelo_t fino = {.parada_us = 700, .maximo_us = 2400, .paso_us = 1, .adelante_us = 860, .atras_us = 2220};

    /* 1 y 2 */
    for (int p = 0; p <= 100; p++) {
        REVISAR(bldc_ancho_acelerador_us(&s1, (float)p) == hw_test_s1(p));
        REVISAR(bldc_ancho_acelerador_us(&s1, (float)p) == driver_viejo_s1(p));
        REVISAR(bldc_ancho_acelerador_us(&s2, (float)p) == hw_test_s2(p));
    }
    REVISAR(bldc_ancho_acelerador_us(&s1, 0.0f) == 700);
    REVISAR(bldc_ancho_acelerador_us(&s1, 10.0f) == 860);
    REVISAR(bldc_ancho_acelerador_us(&s1, 20.0f) == 1040);
    REVISAR(bldc_ancho_acelerador_us(&s1, 30.0f) == 1200);
    REVISAR(bldc_ancho_acelerador_us(&s1, 100.0f) == 2400);
    REVISAR(bldc_ancho_sentido_us(&s1, false) == 860);
    REVISAR(bldc_ancho_sentido_us(&s1, true) == 2220);
    REVISAR(driver_viejo_s1(10) == 860 && driver_viejo_s1(90) == 2220); /* las dos lineas de sentido */

    /* 3 */
    REVISAR(bldc_ancho_acelerador_us(&s1, -5.0f) == 700);
    REVISAR(bldc_ancho_acelerador_us(&s1, NAN) == 700);
    REVISAR(bldc_ancho_acelerador_us(&s1, INFINITY) == 2400);
    REVISAR(bldc_ancho_acelerador_us(&s1, 250.0f) == 2400);
    REVISAR(bldc_ancho_acelerador_us(&s1, 1e-6f) == 700);
    for (float p = -10.0f; p <= 120.0f; p += 0.37f) {
        uint16_t a = bldc_ancho_acelerador_us(&s1, p);
        REVISAR(a >= 700 && a <= 2400 && (a - 700) % 20 == 0);
    }

    /* 4 */
    REVISAR(bldc_ancho_acelerador_us(&fino, 10.0f) == 870);
    REVISAR(bldc_ancho_acelerador_us(&fino, 20.0f) == 1040);
    REVISAR(bldc_ancho_acelerador_us(&fino, 30.0f) == 1210);
    uint16_t anterior = 0;
    for (int i = 0; i <= 10000; i++) {
        uint16_t a = bldc_ancho_acelerador_us(&fino, (float)i / 100.0f);
        REVISAR(a >= anterior);
        anterior = a;
    }

    /* 5 */
    REVISAR(bldc_modelo_valido(&s1, 20000));
    REVISAR(bldc_modelo_valido(&s2, 20000));
    REVISAR(!bldc_modelo_valido(NULL, 20000));
    REVISAR(!bldc_modelo_valido(&s1, 2000)); /* 2400 us no cabe en 2 ms */
    bldc_modelo_t malo = s1;
    malo.paso_us = 0;
    REVISAR(!bldc_modelo_valido(&malo, 20000));
    malo = s1;
    malo.maximo_us = 600; /* maximo por debajo de la parada */
    REVISAR(!bldc_modelo_valido(&malo, 20000));
    malo = s1;
    malo.atras_us = malo.adelante_us;
    REVISAR(!bldc_modelo_valido(&malo, 20000));

    if (g_fallas == 0) {
        printf("test_bldc: todo bien (modelo de S1 igual a striker_hw_test y al driver viejo en 0..100 %%)\n");
    }
    return g_fallas == 0 ? 0 : 1;
}
