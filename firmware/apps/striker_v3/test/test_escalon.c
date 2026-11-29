/*
 * Pruebas en la PC de las metricas de un escalon de velocidad (main/escalon.c, P5a).
 *
 * Arma respuestas con resultado conocido, guardadas como las guarda T_ctrl
 * (enteros de 16 bits en centesimas, una muestra por ms), y revisa cada
 * metrica: primer orden (subida = tau ln 9, sin sobrepaso), segundo orden
 * subamortiguado (sobrepaso exp(-pi zeta / raiz(1 - zeta^2))), consigna
 * negativa (las mismas metricas), una rueda que no llega (salida en el limite),
 * el ruido y los casos que no se pueden calcular.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "escalon.h"

#define N_MAX 5000
#define ESCALA 0.01f
#define PI_D 3.14159265358979323846

static int g_fallas = 0;
static int g_revisiones = 0;
static int16_t s_med[N_MAX];
static int16_t s_sal[N_MAX];

#define REVISAR(c)                                                    \
    do {                                                              \
        g_revisiones++;                                               \
        if (!(c)) {                                                   \
            printf("FALLA %s:%d: %s\n", __FILE__, __LINE__, #c);      \
            g_fallas++;                                               \
        }                                                             \
    } while (0)

static int16_t centesimas(double x)
{
    return (int16_t)lround(x * 100.0);
}

/* Generador congruencial: ruido repetible. */
static uint32_t s_azar = 12345u;
static double azar(void)
{
    s_azar = s_azar * 1664525u + 1013904223u;
    return (double)(s_azar >> 8) / 16777216.0;
}

static void primer_orden(void)
{
    const double r = 5.0, tau = 0.100;
    for (int i = 0; i < 3000; i++) {
        double t = i * 1e-3;
        s_med[i] = centesimas(r * (1.0 - exp(-t / tau)));
        s_sal[i] = centesimas(12.0);
    }
    escalon_metricas_t m;
    REVISAR(escalon_metricas(s_med, s_sal, 3000, ESCALA, (float)r, 30.0f, &m));
    /* tau ln 9 = 219,7 ms; con muestras cada 1 ms y centesimas, +-2 ms. */
    REVISAR(abs(m.subida_ms - 220) <= 2);
    REVISAR(abs(m.t10_ms - 11) <= 1);    /* tau ln(1/0,9) = 10,5 ms */
    REVISAR(m.sobrepaso_pct == 0.0f);
    REVISAR(fabsf(m.final - 5.0f) < 0.01f);
    REVISAR(fabsf(m.error_final_pct) < 0.2f);
    REVISAR(abs(m.establecimiento_ms - 300) <= 2); /* tau ln 20 = 299,6 ms */
    REVISAR(m.ruido < 0.01f);
    REVISAR(m.saturada_ms == 0 && fabsf(m.salida_max - 12.0f) < 0.01f);
    REVISAR(escalon_cumple_sobrepaso(&m) && escalon_cumple_error(&m) && escalon_cumple_subida(&m));
}

/* Segundo orden: y = r [1 - e^(-zeta wn t) (cos wd t + zeta/raiz(1-zeta^2) sin wd t)]. */
static double segundo(double t, double zeta, double wn)
{
    const double wd = wn * sqrt(1.0 - zeta * zeta);
    return 1.0 - exp(-zeta * wn * t) * (cos(wd * t) + zeta / sqrt(1.0 - zeta * zeta) * sin(wd * t));
}

static void segundo_orden(double signo)
{
    const double r = 10.0 * signo, zeta = 0.5, wn = 20.0;
    for (int i = 0; i < 4000; i++) {
        s_med[i] = centesimas(r * segundo(i * 1e-3, zeta, wn));
        s_sal[i] = centesimas(signo * (i < 80 ? 30.0 : 24.0));
    }
    escalon_metricas_t m;
    REVISAR(escalon_metricas(s_med, s_sal, 4000, ESCALA, (float)r, 30.0f, &m));
    const double sp = 100.0 * exp(-PI_D * zeta / sqrt(1.0 - zeta * zeta)); /* 16,30 % */
    REVISAR(fabs(m.sobrepaso_pct - sp) < 0.1);
    /* Pico en pi / wd = 181,4 ms; en centesimas la cima es plana unos +-4 ms
     * y se toma su primera muestra. */
    REVISAR(m.t_pico_ms >= 176 && m.t_pico_ms <= 182);
    REVISAR(fabsf(m.pico - (float)(r * (1.0 + sp / 100.0))) < 0.02f);
    REVISAR(fabsf(m.final - (float)r) < 0.01f);
    REVISAR(m.saturada_ms == 80);
    REVISAR(fabsf(m.salida_final - (float)(signo * 24.0)) < 0.01f);
    REVISAR(m.subida_ms > 0 && m.subida_ms < 100);
    REVISAR(m.establecimiento_ms > 200 && m.establecimiento_ms < 400);
    REVISAR(escalon_cumple_sobrepaso(&m) && escalon_cumple_subida(&m));
    if (signo > 0) {
        /* La consigna negativa da exactamente las mismas metricas. */
        escalon_metricas_t pos = m;
        for (int i = 0; i < 4000; i++) {
            s_med[i] = (int16_t)-s_med[i];
            s_sal[i] = (int16_t)-s_sal[i];
        }
        REVISAR(escalon_metricas(s_med, s_sal, 4000, ESCALA, (float)-r, 30.0f, &m));
        REVISAR(m.sobrepaso_pct == pos.sobrepaso_pct && m.subida_ms == pos.subida_ms &&
                m.establecimiento_ms == pos.establecimiento_ms && m.saturada_ms == pos.saturada_ms);
        REVISAR(m.final == -pos.final && m.pico == -pos.pico && m.error_final_pct == pos.error_final_pct);
    }
}

/* Motor 3 a 10 rad/s con el limite de 30 %: llega a 9,7 y la salida se queda en el limite. */
static void no_llega(void)
{
    for (int i = 0; i < 3000; i++) {
        s_med[i] = centesimas(7.0 * (1.0 - exp(-i * 1e-3 / 0.12)));
        s_sal[i] = centesimas(30.0);
    }
    escalon_metricas_t m;
    REVISAR(escalon_metricas(s_med, s_sal, 3000, ESCALA, 10.0f, 30.0f, &m));
    REVISAR(m.t90_ms == -1 && m.subida_ms == -1);
    REVISAR(fabsf(m.error_final_pct - 30.0f) < 0.1f);
    REVISAR(m.establecimiento_ms == -1);
    REVISAR(m.saturada_ms == 3000);
    REVISAR(!escalon_cumple_error(&m) && !escalon_cumple_subida(&m) && escalon_cumple_sobrepaso(&m));
}

/* Ruido gaussiano de 0,05 rad/s sobre 5 rad/s: la desviacion medida se parece. */
static void ruido(void)
{
    for (int i = 0; i < 3000; i++) {
        double u1 = azar() + 1e-12, u2 = azar();
        double g = sqrt(-2.0 * log(u1)) * cos(2.0 * PI_D * u2);
        s_med[i] = centesimas(5.0 + 0.05 * g);
        s_sal[i] = centesimas(12.0);
    }
    escalon_metricas_t m;
    REVISAR(escalon_metricas(s_med, s_sal, 3000, ESCALA, 5.0f, 30.0f, &m));
    REVISAR(fabsf(m.ruido - 0.05f) < 0.008f);
    REVISAR(fabsf(m.final - 5.0f) < 0.01f);
}

static void no_se_calcula(void)
{
    escalon_metricas_t m;
    memset(s_med, 0, sizeof(s_med));
    REVISAR(!escalon_metricas(s_med, s_sal, ESCALON_MIN_MUESTRAS - 1, ESCALA, 5.0f, 30.0f, &m));
    REVISAR(!escalon_metricas(s_med, s_sal, 3000, ESCALA, 0.0f, 30.0f, &m));
    REVISAR(!escalon_metricas(NULL, s_sal, 3000, ESCALA, 5.0f, 30.0f, &m));
    REVISAR(!escalon_metricas(s_med, s_sal, 3000, 0.0f, 5.0f, 30.0f, &m));
    /* Rueda quieta: no llega a nada y el error es 100 %. */
    REVISAR(escalon_metricas(s_med, s_sal, 3000, ESCALA, 5.0f, 30.0f, &m));
    REVISAR(m.t10_ms == -1 && m.subida_ms == -1 && fabsf(m.error_final_pct - 100.0f) < 1e-3f);
}

int main(void)
{
    primer_orden();
    segundo_orden(1.0);
    segundo_orden(-1.0);
    no_llega();
    ruido();
    no_se_calcula();
    if (g_fallas != 0) {
        printf("test_escalon: %d fallas de %d revisiones\n", g_fallas, g_revisiones);
        return 1;
    }
    printf("test_escalon: %d revisiones, todas bien\n", g_revisiones);
    return 0;
}
