/*
 * Striker v3 - ordenes de prueba de motor del modo Calibracion (P4a).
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

static bool IRAM_ATTR vacia(const orden_motor_t *o)
{
    return o->duracion_ms == 0 || (o->pct[0] == 0.0f && o->pct[1] == 0.0f && o->pct[2] == 0.0f);
}

bool IRAM_ATTR prueba_motor_paso(prueba_motor_t *p, const orden_motor_t *nueva, bool armado, uint32_t ahora_ms,
                                 float pct[3])
{
    /* Primero el desarmado: si T_supervisor desarmo y ademas dejo una orden
     * vacia en el buzon, el motivo que queda es "salida del modo armado". */
    if (p->seq_activa != 0 && !armado) {
        terminar(p, PM_FIN_DESARMADO);
    }
    /* Solo cuenta una orden mas nueva que la ultima vista (T_supervisor
     * numera en orden creciente): una seq vieja nunca vuelve a aplicarse. */
    if (nueva != NULL && (int32_t)(nueva->seq - p->seq_vista) > 0) {
        p->seq_vista = nueva->seq;
        if (p->seq_activa != 0) {
            terminar(p, PM_FIN_REEMPLAZADA);
        }
        if (!vacia(nueva)) {
            if (armado) {
                p->seq_activa = nueva->seq;
                for (int i = 0; i < 3; i++) {
                    p->pct[i] = nueva->pct[i];
                }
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

void IRAM_ATTR prueba_motor_cortar(prueba_motor_t *p)
{
    if (p->seq_activa != 0) {
        terminar(p, PM_FIN_CORTADA);
    }
}
