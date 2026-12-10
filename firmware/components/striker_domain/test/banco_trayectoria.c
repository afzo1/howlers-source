/*
 * Envoltura de mov_calculation.c del banco (compilado tal cual) para la prueba
 * de ExcitationTrajectory. Reproduce lo que pasa en el banco cada ms: las tres
 * tareas de control (R, L y B) llaman una vez cada una a multiple_movements()
 * con el movements[] de control_main.c, y cada una pasa la velocidad del
 * cuerpo a la consigna de su rueda con cal_lin_to_ang_velocity().
 */
#include "mov_calculation.h"

static Movement s_mov[] = {
    {LINEAR, true, 12, 90, .0, 10.0f},
    {LINEAR, true, 10, 0, .0, 5.0f},
    {LINEAR, false, 20, 0, .0, 7.0f},
    {CIRCULAR, true, 5, 360, 20.0f, (360.0 / 360.0) * 2 * PI * 20.0f / 5},
};

/* Un ms del banco. sp: consignas de R, L y B. cero: 1 si alguna llamada del
 * círculo dio velocidad cero (el banco reinicia la vuelta). Devuelve 1 cuando
 * multiple_movements() ya dijo que terminó. */
int banco_ms(float sp[3], int *cero)
{
    static const uint8_t sel[3] = {2, 0, 1}; /* R, L, B -> vel_selection del banco */
    int fin = 0;
    *cero = 0;
    for (int i = 0; i < 3; i++) {
        float x = 0.0f, y = 0.0f;
        if (multiple_movements(s_mov, 4, &x, &y)) {
            fin = 1;
        }
        if (x == 0.0f && y == 0.0f) {
            *cero = 1;
        }
        cal_lin_to_ang_velocity(x, y, sel[i], &sp[i]);
    }
    return fin;
}
