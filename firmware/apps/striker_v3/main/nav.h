/*
 * Striker v3 - navegacion (P6b): T_nav cada 10 ms.
 *
 * - Odometria: giro de cada rueda en el ciclo (vueltas enteras mas el giro
 *   dentro de la vuelta, de encoders_estado) por la cinematica.
 * - EKF de 6 estados con la odometria y el rumbo y el giro de la IMU.
 * - Teleop: la velocidad del cuerpo de mb_ctrl_cmd mientras este vigente.
 * - Ruta: la referencia (con 0,15 s de anticipo), el seguidor y la cinematica;
 *   se aborta si el error pasa de 30 cm o 30 grados durante 0,5 s.
 * - Consignas de rueda (limitadas a max_wheel_rad_s) en mb_wheel_sp, con su
 *   hora: T_ctrl las da por vencidas a los 30 ms.
 * - Estado para T_supervisor en mb_nav_status y tramas de telemetria.
 * - Registro de la ultima ruta a 50 Hz en la PSRAM ('volcar_ruta').
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mensajes.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Fin de ruta en estado_nav_t.fin_ruta */
typedef enum {
    NAV_FIN_NINGUNO = 0,
    NAV_FIN_TERMINADA,  /* recorrio la ruta y se detuvo */
    NAV_FIN_ERROR,      /* error de mas de 30 cm o 30 grados durante 0,5 s */
    NAV_FIN_ESTIMADOR,  /* el estimador dejo de estar sano */
    NAV_FIN_SIN_RUTA,   /* entro en Ruta sin una ruta preparada */
    NAV_FIN_GIRO,       /* las ruedas y la IMU giran al reves 0,3 s (signo mal puesto) */
} nav_fin_t;

void nav_iniciar(void);                /* app_main, antes de las tareas */
void nav_ciclo(int64_t liberacion_us); /* T_nav */

/* Geometria en uso (la de robot.cpp o la de 'geometria'). */
void nav_geometria(float *r_m, float *l_m, bool *ok);
/* La valida y T_nav la aplica en su siguiente ciclo, solo fuera de Teleop y
 * Ruta (la consola lo pide en Idle). */
bool nav_fijar_geometria(float r_m, float l_m, char *err, size_t cap);

/* Giro por patinaje que T_nav resta de la orden (rad/s por m/s de vx y de vy;
 * robot.cpp). Cambiarlo vale desde el ciclo siguiente, tambien en Teleop y
 * Ruta; 0 0 lo apaga y al reiniciar vuelve el de robot.cpp. */
void nav_patinaje(float *x_rad_m, float *y_rad_m);
bool nav_fijar_patinaje(float x_rad_m, float y_rad_m, char *err, size_t cap);

/* Prueba de seguridad del P7 (7.5, consigna vencida): T_nav deja de mandar
 * consignas de rueda durante ms (de 50 a 1000), desde su siguiente ciclo. */
void nav_congelar_consignas(uint32_t ms);

/* Valida una ruta y la deja lista para el proximo modo Ruta; da su duracion. */
bool nav_preparar_ruta(ruta_t tipo, float a, float b, float v, float *duracion_s, char *err, size_t cap);

/* Ruta por puntos (P6a, de la red): n puntos (x, y, theta, t), el primero en
 * (0, 0, 0) con t = 0. Igual que nav_preparar_ruta. */
bool nav_preparar_puntos(const float (*pts)[4], int n, float *duracion_s, char *err, size_t cap);

/* Texto corto del fin de una ruta para la telemetria ("" si no hay). */
const char *nav_fin_texto(uint8_t fin);

/* Velocidades maximas del cuerpo (RobotConfig). */
void nav_limites(float *v_max_m_s, float *w_max_rad_s);

/* Pose en (0, 0, 0) en el siguiente ciclo (fuera de una ruta). */
void nav_reiniciar_pose(void);

typedef struct {
    bool hay;          /* T_nav ya corrio */
    bool cinematica;   /* geometria valida */
    bool sano;         /* EKF */
    bool odo_ok;       /* encoders al dia */
    bool imu_ok;       /* IMU al dia */
    float x, y, th;    /* EKF, m y rad */
    float vx, vy, w;   /* velocidad del cuerpo estimada */
    float std_pos, std_th;
    float x_odo, y_odo, th_odo; /* solo ruedas, desde el ultimo reinicio */
    float th_imu;               /* rumbo de la IMU desde el ultimo reinicio */
    uint32_t rechazos_imu, reanclajes;
    uint32_t giro_al_reves;     /* ciclos con el giro de las ruedas y el de la IMU de signo
                                   contrario, los dos de mas de 0,5 rad/s (desde el reinicio) */
    float giro_rad[3];          /* giro de cada rueda desde el ultimo reinicio */
    /* ruta */
    bool en_ruta;
    uint8_t fin;                /* nav_fin_t de la ultima ruta */
    uint8_t tipo_ruta;          /* striker::RouteType */
    float t_s, dur_s;
    float xr, yr, thr, ex, ey, eth;
    float rms_ex, rms_ey, rms_eth, max_pos, max_th; /* de la ultima ruta, hasta su duracion */
    uint32_t muestras;          /* en el registro */
    uint32_t limitadas;         /* ciclos con una rueda en su maximo (ultima ruta o teleop) */
    uint32_t ciclos;
} nav_info_t;

void nav_info(nav_info_t *i);

/* CSV de la ultima ruta por consola (fuera de una ruta). */
void nav_volcar(void);

#ifdef __cplusplus
}
#endif
