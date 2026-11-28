/*
 * Pruebas en la PC de las ordenes de prueba de motor (main/prueba_motor.c, P4a).
 *
 * Simula T_ctrl activacion por activacion (1 ms) y revisa las reglas de
 * seguridad: la orden dura exactamente lo pedido, solo se aplica armado,
 * termina al desarmar y nunca se retoma, una orden nueva reemplaza a la vieja,
 * una vacia solo cancela, el corte de T_ctrl la termina, y el reloj puede dar
 * la vuelta (2^32 ms) sin problema.
 */
#include <stdio.h>
#include <string.h>

#include "prueba_motor.h"

static int g_fallas = 0;

#define REVISAR(c)                                                    \
    do {                                                              \
        if (!(c)) {                                                   \
            printf("FALLA %s:%d: %s\n", __FILE__, __LINE__, #c);      \
            g_fallas++;                                               \
        }                                                             \
    } while (0)

static orden_motor_t orden(uint32_t seq, int motor, float pct, uint32_t ms)
{
    orden_motor_t o;
    memset(&o, 0, sizeof(o));
    o.seq = seq;
    if (motor >= 1 && motor <= 3) {
        o.pct[motor - 1] = pct;
    }
    o.duracion_ms = ms;
    return o;
}

/* Corre n activaciones con el buzon fijo; devuelve en cuantas hubo potencia. */
static uint32_t correr(prueba_motor_t *p, const orden_motor_t *buzon, bool armado, uint32_t *ahora, uint32_t n)
{
    uint32_t con_potencia = 0;
    float pct[3];
    for (uint32_t i = 0; i < n; i++) {
        if (prueba_motor_paso(p, buzon, armado, *ahora, pct)) {
            con_potencia++;
            REVISAR(pct[0] != 0.0f || pct[1] != 0.0f || pct[2] != 0.0f);
        } else {
            REVISAR(pct[0] == 0.0f && pct[1] == 0.0f && pct[2] == 0.0f);
        }
        (*ahora)++;
    }
    return con_potencia;
}

static void duracion_exacta(uint32_t inicio)
{
    prueba_motor_t p;
    memset(&p, 0, sizeof(p));
    uint32_t t = inicio;
    orden_motor_t o = orden(1, 2, 10.0f, 3000);
    REVISAR(correr(&p, &o, true, &t, 5000) == 3000);
    REVISAR(p.fin_seq == 1 && p.fin_motivo == PM_FIN_TIEMPO);
    REVISAR(p.aplicadas == 1 && p.terminadas[PM_FIN_TIEMPO] == 1);
    /* La misma orden sigue en el buzon: no se repite. */
    REVISAR(correr(&p, &o, true, &t, 5000) == 0);
}

int main(void)
{
    float pct[3];

    /* 1. Duracion exacta, tambien cuando el reloj de T_ctrl da la vuelta. */
    duracion_exacta(0);
    duracion_exacta(0xFFFFFFFFu - 1500u);

    /* 2. Desarmado: no se aplica y se descarta para siempre. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 100;
        orden_motor_t o = orden(7, 1, 20.0f, 2000);
        REVISAR(correr(&p, &o, false, &t, 10) == 0);
        REVISAR(p.fin_seq == 7 && p.fin_motivo == PM_FIN_DESCARTADA);
        REVISAR(correr(&p, &o, true, &t, 3000) == 0); /* al armar despues, nada */
    }

    /* 3. Termina al desarmar y no se retoma al volver a armar. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t o = orden(3, 3, -15.0f, 5000);
        REVISAR(correr(&p, &o, true, &t, 1000) == 1000);
        REVISAR(prueba_motor_paso(&p, &o, true, t, pct) && pct[2] == -15.0f && p.restante_ms == 4000);
        t++;
        REVISAR(!prueba_motor_paso(&p, &o, false, t, pct));
        REVISAR(p.fin_seq == 3 && p.fin_motivo == PM_FIN_DESARMADO);
        t++;
        REVISAR(correr(&p, &o, true, &t, 6000) == 0);
    }

    /* 4. Desarmar y dejar una orden vacia a la vez: el motivo es el desarmado. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t o = orden(4, 2, 10.0f, 3000);
        correr(&p, &o, true, &t, 100);
        orden_motor_t vacia = orden(5, 0, 0.0f, 0);
        REVISAR(!prueba_motor_paso(&p, &vacia, false, t, pct));
        REVISAR(p.fin_seq == 4 && p.fin_motivo == PM_FIN_DESARMADO);
    }

    /* 5. Una orden nueva reemplaza a la anterior; una de 0 % solo cancela. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t a = orden(10, 1, 10.0f, 3000);
        orden_motor_t b = orden(11, 2, 20.0f, 1000);
        orden_motor_t cero = orden(12, 2, 0.0f, 1500);
        REVISAR(correr(&p, &a, true, &t, 500) == 500);
        REVISAR(prueba_motor_paso(&p, &b, true, t, pct) && pct[0] == 0.0f && pct[1] == 20.0f);
        REVISAR(p.fin_seq == 10 && p.fin_motivo == PM_FIN_REEMPLAZADA);
        t++;
        REVISAR(correr(&p, &b, true, &t, 2000) == 999);
        REVISAR(p.fin_seq == 11 && p.fin_motivo == PM_FIN_TIEMPO);
        REVISAR(correr(&p, &a, true, &t, 10) == 0);    /* una seq vieja no se vuelve a aplicar */
        REVISAR(correr(&p, &cero, true, &t, 10) == 0); /* 0 % solo cancela */
        REVISAR(p.aplicadas == 2);
    }

    /* 6. Corte de T_ctrl (activaciones perdidas). */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t o = orden(20, 1, 30.0f, 5000);
        correr(&p, &o, true, &t, 10);
        prueba_motor_cortar(&p);
        REVISAR(p.seq_activa == 0 && p.fin_seq == 20 && p.fin_motivo == PM_FIN_CORTADA);
        REVISAR(correr(&p, &o, true, &t, 100) == 0);
        prueba_motor_cortar(&p); /* sin orden activa no cambia nada */
        REVISAR(p.terminadas[PM_FIN_CORTADA] == 1);
    }

    /* 7. Buzon vacio (NULL): nada. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        REVISAR(correr(&p, NULL, true, &t, 100) == 0 && p.aplicadas == 0);
    }

    if (g_fallas == 0) {
        printf("test_prueba_motor: todo bien\n");
    }
    return g_fallas == 0 ? 0 : 1;
}
