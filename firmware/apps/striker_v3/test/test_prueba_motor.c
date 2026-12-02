/*
 * Pruebas en la PC de las ordenes de prueba de motor (main/prueba_motor.c, P4a).
 *
 * Simula T_ctrl activacion por activacion (1 ms) y revisa las reglas de
 * seguridad: la orden dura exactamente lo pedido, solo se aplica armado,
 * termina al desarmar y nunca se retoma, una orden nueva reemplaza a la vieja,
 * una vacia solo cancela, el corte de T_ctrl la termina, y el reloj puede dar
 * la vuelta (2^32 ms) sin problema. Ordenes de velocidad (P5a): las mismas
 * reglas, la potencia en 0 (la pone el PID), el aviso de inicio, las mal
 * formadas no se aplican y el fin por atasco.
 */
#include <math.h>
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

static orden_motor_t orden_vel(uint32_t seq, int rueda, float consigna, uint32_t ms, float limite)
{
    orden_motor_t o;
    memset(&o, 0, sizeof(o));
    o.seq = seq;
    o.tipo = ORDEN_VELOCIDAD;
    o.rueda = (uint8_t)rueda;
    o.consigna_rad_s = consigna;
    o.limite_pct = limite;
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

    /* 8. Orden de velocidad: dura lo pedido, avisa su inicio una sola vez y
     * deja la potencia en 0 (la calcula el PID en T_ctrl). */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t o = orden_vel(30, 2, -5.0f, 2000, 30.0f);
        uint32_t activas = 0, inicios = 0;
        for (int i = 0; i < 3000; i++) {
            if (prueba_motor_paso(&p, &o, true, t++, pct)) {
                activas++;
                REVISAR(pct[0] == 0.0f && pct[1] == 0.0f && pct[2] == 0.0f);
                REVISAR(p.tipo == ORDEN_VELOCIDAD && p.rueda == 2 && p.consigna_rad_s == -5.0f &&
                        p.limite_pct == 30.0f);
            }
            if (p.recien) {
                inicios++;
            }
        }
        REVISAR(activas == 2000 && inicios == 1);
        REVISAR(p.fin_seq == 30 && p.fin_motivo == PM_FIN_TIEMPO && !p.recien);
    }

    /* 9. Velocidad: desarmado se descarta; mal formadas o con consigna 0 no se
     * aplican (solo cancelan); el atasco la termina. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t o = orden_vel(40, 0, 5.0f, 3000, 30.0f);
        REVISAR(!prueba_motor_paso(&p, &o, false, t++, pct) && p.fin_motivo == PM_FIN_DESCARTADA);
        orden_motor_t malas[] = {
            orden_vel(41, 3, 5.0f, 3000, 30.0f),   /* rueda fuera de rango */
            orden_vel(42, 0, 0.0f, 3000, 30.0f),   /* consigna 0 */
            orden_vel(43, 0, 5.0f, 3000, 0.0f),    /* limite 0 */
            orden_vel(44, 0, 5.0f, 3000, -10.0f),  /* limite negativo */
            orden_vel(45, 0, 5.0f, 3000, 150.0f),  /* limite de mas de 100 % */
            orden_vel(46, 0, NAN, 3000, 30.0f),    /* consigna no valida */
            orden_vel(47, 0, 5.0f, 3000, NAN),     /* limite no valido */
            orden_vel(48, 0, 5.0f, 0, 30.0f),      /* duracion 0 */
        };
        for (unsigned k = 0; k < sizeof(malas) / sizeof(malas[0]); k++) {
            REVISAR(!prueba_motor_paso(&p, &malas[k], true, t++, pct));
        }
        orden_motor_t raro = orden(49, 1, 10.0f, 1000);
        raro.tipo = 7; /* tipo desconocido */
        REVISAR(!prueba_motor_paso(&p, &raro, true, t++, pct));
        REVISAR(p.aplicadas == 0);

        orden_motor_t v = orden_vel(50, 1, 8.0f, 3000, 30.0f);
        REVISAR(prueba_motor_paso(&p, &v, true, t++, pct) && p.recien);
        REVISAR(prueba_motor_paso(&p, &v, true, t++, pct) && !p.recien);
        prueba_motor_terminar(&p, PM_FIN_ATASCO);
        REVISAR(p.seq_activa == 0 && p.fin_seq == 50 && p.fin_motivo == PM_FIN_ATASCO);
        REVISAR(p.terminadas[PM_FIN_ATASCO] == 1);
        REVISAR(!prueba_motor_paso(&p, &v, true, t++, pct)); /* no se retoma */
        prueba_motor_terminar(&p, PM_FIN_ATASCO);              /* sin orden: nada */
        REVISAR(p.terminadas[PM_FIN_ATASCO] == 1);
    }

    /* 10. Una orden de velocidad reemplaza a una de potencia y al reves. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t a = orden(60, 1, 10.0f, 3000);
        orden_motor_t v = orden_vel(61, 0, 5.0f, 3000, 30.0f);
        orden_motor_t b = orden(62, 3, 12.0f, 3000);
        REVISAR(prueba_motor_paso(&p, &a, true, t++, pct) && pct[0] == 10.0f);
        REVISAR(prueba_motor_paso(&p, &v, true, t++, pct) && pct[0] == 0.0f && p.recien);
        REVISAR(p.fin_seq == 60 && p.fin_motivo == PM_FIN_REEMPLAZADA);
        REVISAR(prueba_motor_paso(&p, &b, true, t++, pct) && pct[2] == 12.0f && p.tipo == ORDEN_POTENCIA);
        REVISAR(p.fin_seq == 61 && p.fin_motivo == PM_FIN_REEMPLAZADA);
    }

    /* 11. Autotuning (P5b): mismas reglas; la potencia la calcula T_ctrl. Se
     * aplica solo armada, dura lo pedido y la corta el desarmado; con escala o
     * limite fuera de rango no se aplica. */
    {
        prueba_motor_t p;
        memset(&p, 0, sizeof(p));
        uint32_t t = 0;
        orden_motor_t a = orden_vel(70, 0, 0.4f, 15763, 30.0f);
        a.tipo = ORDEN_AUTOTUNE;
        REVISAR(prueba_motor_paso(&p, &a, true, t++, pct) && p.recien && p.tipo == ORDEN_AUTOTUNE &&
                p.consigna_rad_s == 0.4f && p.limite_pct == 30.0f && pct[0] == 0.0f && pct[1] == 0.0f &&
                pct[2] == 0.0f);
        uint32_t activas = 1;
        for (int i = 0; i < 20000; i++) {
            if (prueba_motor_paso(&p, &a, true, t++, pct)) {
                activas++;
            }
        }
        REVISAR(activas == 15763 && p.fin_seq == 70 && p.fin_motivo == PM_FIN_TIEMPO);
        orden_motor_t b = a;
        b.seq = 71;
        REVISAR(prueba_motor_paso(&p, &b, true, t++, pct));
        REVISAR(!prueba_motor_paso(&p, &b, false, t++, pct) && p.fin_motivo == PM_FIN_DESARMADO);
        float malas[][2] = {{0.0f, 30.0f}, {1.5f, 30.0f}, {-0.4f, 30.0f}, {NAN, 30.0f}, {0.4f, 0.0f}, {0.4f, NAN}};
        for (unsigned k = 0; k < sizeof(malas) / sizeof(malas[0]); k++) {
            orden_motor_t m = orden_vel(80 + k, 0, malas[k][0], 15763, malas[k][1]);
            m.tipo = ORDEN_AUTOTUNE;
            REVISAR(!prueba_motor_paso(&p, &m, true, t++, pct));
        }
    }

    /* P6b: orden de Teleop y Ruta. Solo pide un limite valido; dura lo pedido
     * y se descarta desarmada; un limite malo nunca mueve nada. */
    {
        prueba_motor_t p = {0};
        uint32_t t = 7000;
        float pct[3];
        orden_motor_t n = orden_vel(90, 0, 0.0f, 2300, 40.0f);
        n.tipo = ORDEN_NAV;
        REVISAR(prueba_motor_paso(&p, &n, true, t++, pct) && p.recien && p.tipo == ORDEN_NAV && p.limite_pct == 40.0f &&
                pct[0] == 0.0f && pct[1] == 0.0f && pct[2] == 0.0f);
        uint32_t activas = 1;
        for (int i = 0; i < 5000; i++) {
            if (prueba_motor_paso(&p, &n, true, t++, pct)) {
                activas++;
            }
        }
        REVISAR(activas == 2300 && p.fin_seq == 90 && p.fin_motivo == PM_FIN_TIEMPO);
        n.seq = 91;
        REVISAR(!prueba_motor_paso(&p, &n, false, t++, pct) && p.fin_motivo == PM_FIN_DESCARTADA);
        float malos[] = {0.0f, -5.0f, 120.0f, NAN};
        for (unsigned k = 0; k < sizeof(malos) / sizeof(malos[0]); k++) {
            orden_motor_t m = orden_vel(92 + k, 0, 0.0f, 2000, malos[k]);
            m.tipo = ORDEN_NAV;
            REVISAR(!prueba_motor_paso(&p, &m, true, t++, pct));
        }
        n.seq = 100;
        REVISAR(prueba_motor_paso(&p, &n, true, t++, pct));
        prueba_motor_terminar(&p, PM_FIN_SIN_CONSIGNA);
        REVISAR(!prueba_motor_paso(&p, &n, true, t++, pct) && p.fin_seq == 100 && p.fin_motivo == PM_FIN_SIN_CONSIGNA);
    }

    /* P6a: teleop por la red. "prolongar" alarga la ORDEN_NAV activa sin
     * reiniciarla y nunca empieza una orden. */
    {
        prueba_motor_t p = {0};
        uint32_t t = 9000;
        float pct[3];
        orden_motor_t n = orden_vel(200, 0, 0.0f, 1000, 50.0f);
        n.tipo = ORDEN_NAV;
        orden_motor_t x = n; /* prolongacion */
        x.prolongar = 1;
        /* sin orden activa: se descarta y no mueve nada */
        x.seq = 199;
        REVISAR(!prueba_motor_paso(&p, &x, true, t++, pct) && p.seq_activa == 0 && p.aplicadas == 0);
        REVISAR(prueba_motor_paso(&p, &n, true, t++, pct) && p.recien && p.seq_activa == 200);
        uint32_t activas = 1;
        /* cada 50 ms llega una prolongacion de 1000 ms: la orden sigue 5 s sin reiniciarse */
        for (int i = 0; i < 5000; i++) {
            const orden_motor_t *b = &n;
            if (i % 50 == 49) {
                x.seq = 201 + (uint32_t)i;
                b = &x;
            }
            if (prueba_motor_paso(&p, b, true, t++, pct)) {
                activas++;
                REVISAR(!p.recien && p.seq_activa == 200 && p.limite_pct == 50.0f);
            }
        }
        REVISAR(activas == 5001 && p.prolongadas == 100 && p.aplicadas == 1);
        /* sin mas prolongaciones termina a los 1000 ms de la ultima */
        uint32_t resto = 0;
        while (prueba_motor_paso(&p, &x, true, t++, pct)) {
            resto++;
        }
        REVISAR(resto == 999 && p.fin_seq == 200 && p.fin_motivo == PM_FIN_TIEMPO);
        /* una prolongacion despues del fin no la revive */
        x.seq += 1;
        REVISAR(!prueba_motor_paso(&p, &x, true, t++, pct) && p.seq_activa == 0 && p.aplicadas == 1);
        /* ni despues de un corte (atasco) */
        n.seq = 6000;
        REVISAR(prueba_motor_paso(&p, &n, true, t++, pct));
        prueba_motor_terminar(&p, PM_FIN_ATASCO);
        x.seq = 6001;
        REVISAR(!prueba_motor_paso(&p, &x, true, t++, pct) && p.fin_seq == 6000 && p.fin_motivo == PM_FIN_ATASCO);
        /* ni desarmado; y no alarga una orden de otro tipo */
        n.seq = 6002;
        REVISAR(prueba_motor_paso(&p, &n, true, t++, pct));
        x.seq = 6003;
        REVISAR(!prueba_motor_paso(&p, &x, false, t++, pct) && p.fin_motivo == PM_FIN_DESARMADO);
        orden_motor_t v = orden_vel(6004, 1, 5.0f, 100, 30.0f);
        REVISAR(prueba_motor_paso(&p, &v, true, t++, pct) && p.tipo == ORDEN_VELOCIDAD);
        x.seq = 6005;
        uint32_t pasos = 0;
        while (prueba_motor_paso(&p, &x, true, t++, pct)) {
            pasos++;
        }
        REVISAR(pasos == 99 && p.fin_seq == 6004 && p.fin_motivo == PM_FIN_TIEMPO);
        /* una prolongacion vacia (duracion 0) no cancela */
        n.seq = 6006;
        REVISAR(prueba_motor_paso(&p, &n, true, t++, pct));
        x.seq = 6007;
        x.duracion_ms = 0;
        REVISAR(prueba_motor_paso(&p, &x, true, t++, pct) && p.seq_activa == 6006);
    }

    if (g_fallas == 0) {
        printf("test_prueba_motor: todo bien\n");
    }
    return g_fallas == 0 ? 0 : 1;
}
