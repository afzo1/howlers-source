/*
 * Striker v3 - ordenes de prueba de motor del modo Calibracion (P4a y P5a).
 * Ver prueba_motor.h. Todo en IRAM: lo llama el lazo de T_ctrl.
 */
#include "prueba_motor.h"

#include <stddef.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#define IRAM_ATTR
#endif

static void IRAM_ATTR terminar(prueba_motor_t *p, pm_fin_t motivo)
{
    p->fin_seq = p->seq_activa;
    p->fin_motivo = (uint8_t)motivo;
    p->terminadas[motivo]++;
    p->seq_activa = 0;
    p->restante_ms = 0;
}

/* Una orden vacia solo cancela. Una de velocidad mal formada (rueda fuera de
 * rango, limite no positivo o valores no finitos) tambien cuenta como vacia:
 * nunca mueve nada. */
static bool IRAM_ATTR vacia(const orden_motor_t *o)
{
    if (o->duracion_ms == 0) {
        return true;
    }
    if (o->tipo == ORDEN_VELOCIDAD) {
        const float c = o->consigna_rad_s;
        const float l = o->limite_pct;
        const bool c_ok = (c == c) && c != 0.0f && c > -1e6f && c < 1e6f; /* c == c: no es NaN */
        const bool l_ok = (l == l) && l > 0.0f && l <= 100.0f;
        return o->rueda > 2 || !c_ok || !l_ok;
    }
    if (o->tipo == ORDEN_AUTOTUNE) {
        const float e = o->consigna_rad_s; /* escala de la trayectoria */
        const float l = o->limite_pct;
        const bool e_ok = (e == e) && e > 0.0f && e <= 1.0f;
        const bool l_ok = (l == l) && l > 0.0f && l <= 100.0f;
        return !e_ok || !l_ok;
    }
    if (o->tipo == ORDEN_NAV) {
        const float l = o->limite_pct;
        return !((l == l) && l > 0.0f && l <= 100.0f);
    }
    if (o->tipo != ORDEN_POTENCIA) {
        return true;
    }
    return o->pct[0] == 0.0f && o->pct[1] == 0.0f && o->pct[2] == 0.0f;
}

bool IRAM_ATTR prueba_motor_paso(prueba_motor_t *p, const orden_motor_t *nueva, bool armado, uint32_t ahora_ms,
                                 float pct[3])
{
    /* Primero el desarmado: si T_supervisor desarmo y ademas dejo una orden
     * vacia en el buzon, el motivo que queda es "salida del modo armado". */
    p->recien = false;
    if (p->seq_activa != 0 && !armado) {
        terminar(p, PM_FIN_DESARMADO);
    }
    /* Solo cuenta una orden mas nueva que la ultima vista (T_supervisor
     * numera en orden creciente): una seq vieja nunca vuelve a aplicarse. */
    if (nueva != NULL && (int32_t)(nueva->seq - p->seq_vista) > 0 && nueva->prolongar) {
        /* Teleop por la red (P6a): no es una orden nueva. Solo corre el fin de
         * la ORDEN_NAV activa, sin reiniciar sus PID; sin una activa (ya
         * termino o se corto) se descarta: nunca vuelve a mover nada. */
        p->seq_vista = nueva->seq;
        if (p->seq_activa != 0 && armado && p->tipo == ORDEN_NAV && nueva->tipo == ORDEN_NAV && !vacia(nueva)) {
            p->t_fin_ms = ahora_ms + nueva->duracion_ms;
            p->prolongadas++;
        }
    } else if (nueva != NULL && (int32_t)(nueva->seq - p->seq_vista) > 0) {
        p->seq_vista = nueva->seq;
        if (p->seq_activa != 0) {
            terminar(p, PM_FIN_REEMPLAZADA);
        }
        if (!vacia(nueva)) {
            if (armado) {
                p->seq_activa = nueva->seq;
                p->tipo = nueva->tipo;
                p->rueda = nueva->rueda;
                p->recien = true;
                for (int i = 0; i < 3; i++) {
                    p->pct[i] = (nueva->tipo == ORDEN_POTENCIA) ? nueva->pct[i] : 0.0f;
                }
                p->consigna_rad_s = nueva->consigna_rad_s;
                p->limite_pct = nueva->limite_pct;
                p->t_fin_ms = ahora_ms + nueva->duracion_ms;
                p->aplicadas++;
            } else {
                p->seq_activa = nueva->seq; /* para anotar cual se descarto */
                terminar(p, PM_FIN_DESCARTADA);
            }
        }
        /* Una orden vacia (duracion 0 o potencia 0) solo cancela lo anterior. */
    }
    if (p->seq_activa != 0 && (int32_t)(ahora_ms - p->t_fin_ms) >= 0) {
        terminar(p, PM_FIN_TIEMPO);
    }
    if (p->seq_activa == 0) {
        p->recien = false;
    }
    if (p->seq_activa != 0) {
        for (int i = 0; i < 3; i++) {
            pct[i] = p->pct[i];
        }
        p->restante_ms = p->t_fin_ms - ahora_ms;
        return true;
    }
    pct[0] = pct[1] = pct[2] = 0.0f;
    return false;
}

void IRAM_ATTR prueba_motor_terminar(prueba_motor_t *p, pm_fin_t motivo)
{
    if (p->seq_activa != 0 && motivo > PM_FIN_NINGUNO && motivo < PM_FIN_N) {
        terminar(p, motivo);
        p->recien = false;
    }
}

void IRAM_ATTR prueba_motor_cortar(prueba_motor_t *p)
{
    prueba_motor_terminar(p, PM_FIN_CORTADA);
}
