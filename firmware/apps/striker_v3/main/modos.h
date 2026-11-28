/*
 * Striker v3 - maquina de modos para el codigo en C.
 *
 * Envuelve la funcion de transicion de striker_core (striker/modes.hpp, en
 * C++): el C nunca decide una transicion por su cuenta. Este modulo no usa
 * FreeRTOS, asi que tambien se prueba en la PC (test/test_modos.cpp).
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Mismo orden que striker::Mode (modos.cpp lo comprueba al compilar). */
typedef enum {
    MODO_BOOT = 0,
    MODO_IDLE,
    MODO_TELEOP,
    MODO_RUTA,
    MODO_AUTOTUNE,
    MODO_CALIBRACION,
    MODO_FALLA,
    NUM_MODOS,
} modo_t;

/* Mismo orden que striker::Event. */
typedef enum {
    EV_INIT_OK = 0,
    EV_INIT_FALLO,
    EV_CMD_TELEOP,
    EV_CMD_RUTA,
    EV_CMD_AUTOTUNE,
    EV_CMD_CALIBRAR,
    EV_CMD_PARAR,
    EV_CMD_REARMAR,
    EV_RUTA_FIN,
    EV_AUTOTUNE_FIN,
    EV_AUTOTUNE_FALLO,
    EV_CALIBRACION_FIN,
    EV_ENLACE_PERDIDO,
    EV_BATERIA_CRITICA,
    EV_FALLA_SENSORES,
    EV_DESBORDE_CTRL,
    EV_ULP_PERDIDO,
    NUM_EVENTOS,
} evento_t;

/* Mismo contenido que striker::Guards. */
typedef struct {
    bool bateria_ok;      /* sin aviso de bateria baja */
    bool sensores_ok;     /* encoders e IMU con datos recientes */
    bool enlace_ok;       /* latido de la PC vigente */
    bool estimador_listo; /* estimador inicializado y sano */
    bool falla_resuelta;  /* la causa de la falla ya no esta */
} guardas_t;

/* striker::next(m, e, g). */
modo_t modos_siguiente(modo_t m, evento_t e, const guardas_t *g);

/* striker::motorsArmed(m): true en Teleop, Ruta, Autotune y Calibracion. */
bool modos_armado(modo_t m);

/* Nombre corto del modo: boot, idle, teleop, ruta, autotune, calibracion, falla. */
const char *modos_nombre(modo_t m);

/* Modo que se puede pedir por nombre (idle, teleop, ruta, autotune o
 * calibracion). Devuelve false si el nombre no es uno de esos. */
bool modos_desde_nombre(const char *nombre, modo_t *m);

/* Evento que corresponde a pedir el modo m (idle -> EV_CMD_PARAR, etc.).
 * NUM_EVENTOS si ese modo no se puede pedir. */
evento_t modos_evento_para(modo_t m);

/* Si el evento e no cambia el modo m, explica por que en un texto corto
 * (ASCII, sin tildes). Devuelve NULL si el evento si cambia el modo. */
const char *modos_motivo(modo_t m, evento_t e, const guardas_t *g);

#ifdef __cplusplus
}
#endif
