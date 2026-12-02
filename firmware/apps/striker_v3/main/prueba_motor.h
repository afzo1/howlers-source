/*
 * Striker v3 - ordenes de prueba de motor del modo Calibracion (P4a).
 *
 * La logica que decide si una orden se aplica y cuando termina, separada del
 * hardware y de FreeRTOS para probarla en la PC (test/test_prueba_motor.c).
 * La usa solo T_ctrl, una vez por activacion, con su propio reloj en ms.
 *
 * Reglas de seguridad:
 *  - Una orden se aplica solo si los motores estan armados cuando T_ctrl la
 *    ve. Si llega desarmado, se descarta: nunca se aplica despues.
 *  - Dura exactamente duracion_ms activaciones de T_ctrl desde que la ve (las
 *    perdidas tambien cuentan como tiempo).
 *  - Termina antes si se desarma, si llega otra orden o si T_ctrl la corta
 *    (activaciones perdidas, o en P5a una rueda que no sigue la consigna).
 *    Una orden terminada no se retoma nunca, aunque se vuelva a armar con la
 *    misma orden en el buzon.
 *
 * Las ordenes de velocidad (P5a) siguen las mismas reglas; aqui solo se
 * deciden su inicio y su fin: el PID lo corre T_ctrl (motores.cpp).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "mensajes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PM_FIN_NINGUNO = 0,
    PM_FIN_TIEMPO,      /* se cumplio la duracion */
    PM_FIN_DESARMADO,   /* se salio del modo armado */
    PM_FIN_REEMPLAZADA, /* llego otra orden */
    PM_FIN_DESCARTADA,  /* llego con los motores desarmados: no se aplico */
    PM_FIN_CORTADA,     /* T_ctrl paro los motores (activaciones perdidas o ULP perdido) */
    PM_FIN_ATASCO,      /* P5a: la rueda no siguio la consigna con la salida al limite */
    PM_FIN_SIN_CONSIGNA, /* P6b: T_nav dejo de enviar consignas de rueda */
    PM_FIN_N
} pm_fin_t;

typedef struct {
    uint32_t seq_vista;  /* ultima orden leida del buzon */
    uint32_t seq_activa; /* 0 = ninguna */
    uint8_t tipo;        /* tipo_orden_t de la orden activa */
    uint8_t rueda;       /* ORDEN_VELOCIDAD: 0..2 */
    bool recien;         /* la orden activa empezo en este paso */
    float pct[3];        /* ORDEN_POTENCIA */
    float consigna_rad_s; /* ORDEN_VELOCIDAD */
    float limite_pct;     /* ORDEN_VELOCIDAD */
    uint32_t t_fin_ms;
    uint32_t restante_ms;
    uint32_t fin_seq;    /* ultima orden que termino o se descarto */
    uint8_t fin_motivo;  /* pm_fin_t */
    uint32_t aplicadas;
    uint32_t prolongadas; /* ORDEN_NAV alargadas por la teleop de la red (P6a) */
    uint32_t terminadas[PM_FIN_N]; /* por motivo */
} prueba_motor_t;

/* Un paso por activacion de T_ctrl. nueva: lo que hay en el buzon (NULL si
 * esta vacio); solo cuenta si su seq es mayor que la ultima vista. Deja en pct
 * la potencia de cada motor (todo en 0 sin orden activa y con una orden de
 * velocidad, cuya potencia calcula el PID) y devuelve true si hay orden activa. */
bool prueba_motor_paso(prueba_motor_t *p, const orden_motor_t *nueva, bool armado, uint32_t ahora_ms, float pct[3]);

/* Termina la orden activa, si hay, con ese motivo (lo usa T_ctrl). */
void prueba_motor_terminar(prueba_motor_t *p, pm_fin_t motivo);

/* Termina la orden activa, si hay (T_ctrl, al perder activaciones). */
void prueba_motor_cortar(prueba_motor_t *p);

#ifdef __cplusplus
}
#endif
