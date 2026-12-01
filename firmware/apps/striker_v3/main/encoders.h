/*
 * Striker v3 - encoders y vigilante del ULP para el codigo en C (P4b).
 *
 * Envuelve los encoders del ULP (striker_hal/ulp_encoders.h) y el estimador
 * de angulo y velocidad (striker_domain/encoder_velocity.hpp) del robot
 * elegido en menuconfig. Sin robot, el ULP no arranca y no se toca el ADC.
 * Quien llama que:
 *   app_main:     encoders_iniciar(), antes de crear las tareas (Core 0).
 *   T_ctrl:       encoders_latido() y encoders_ciclo() en cada activacion, en IRAM.
 *   T_supervisor: encoders_vigilancia(), encoders_confirmar(), encoders_calibrar(),
 *                 encoders_ok() (guarda de sensores) y encoders_medida().
 *   Consola:      encoders_estado(), encoders_diag().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "striker_hal/ulp_encoders.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ENC_N 3

/* Core 0, una vez. false si habia robot y el ULP no arranco (encoders_error). */
bool encoders_iniciar(void);
bool encoders_hay(void);      /* hay robot: el ULP debe estar corriendo */
bool encoders_inicio_ok(void);
const char *encoders_error(void);
/* Lo que dejo el vigilante antes de este arranque (reinicio por el ULP). */
const ulp_enc_previo_t *encoders_previo(void);

/* T_ctrl (IRAM). encoders_latido: el latido para el vigilante del ULP (salvo
 * durante prueba_vigilancia). encoders_ciclo: lee la ultima ronda del ULP y
 * actualiza angulos y velocidades; seq_orden es la orden de prueba de motor
 * activa (para medir su velocidad media). Devuelve true en la activacion en
 * que el ULP deja de publicar rondas (2 ms sin una nueva: UlpLost). */
void encoders_latido(void);
bool encoders_ciclo(uint32_t ahora_ms, uint32_t seq_orden, uint32_t restante_ms);

/* T_ctrl (IRAM), despues de encoders_ciclo: velocidad filtrada de cada rueda
 * en rad/s (la que le da el banco al PID antes de su segundo filtro). Sin
 * robot: 0. */
void encoders_velocidades(float v[ENC_N]);

/* T_ctrl (IRAM): giro acumulado de cada rueda en rad desde el arranque, sin
 * filtrar (para el registro del escalon). Sin robot: 0. */
void encoders_posiciones(float p[ENC_N]);

/* Rondas frescas (sin UlpLost). Sin robot: false. */
bool encoders_ok(void);

/* T_supervisor. */
void encoders_vigilancia(bool activa); /* motores armados: vigilancia activa */
void encoders_confirmar(void);         /* atiende un aviso: el ULP ya no reinicia */
bool encoders_calibrar(void);          /* reloj del ULP; cada 10 s */
void encoders_cortar_latido(bool cortar); /* prueba_vigilancia */
bool encoders_latido_cortado(void);

/* Velocidad media de cada rueda durante una orden de prueba de motor, sin su
 * primer cuarto (como striker_hw_test), y tension minima y maxima de cada
 * encoder durante toda la orden. */
typedef struct {
    uint32_t seq;          /* orden medida (0 = ninguna) */
    bool con_cola;         /* la orden duro lo suficiente para medir sin el arranque */
    float rad_s[ENC_N];    /* velocidad media de la rueda */
    float vueltas[ENC_N];  /* vueltas de la rueda en toda la orden */
    uint16_t mv_min[ENC_N];
    uint16_t mv_max[ENC_N];
} enc_medida_t;
/* true si ya hay medida de esa orden. */
bool encoders_medida(uint32_t seq, enc_medida_t *m);

/* Copia para la consola. */
typedef struct {
    bool hay;
    bool ok;
    uint32_t ronda;
    uint16_t crudo[ENC_N];
    uint16_t mv[ENC_N];
    float angulo_gr[ENC_N];
    float rad_s[ENC_N];
    float vueltas[ENC_N];  /* giro acumulado de la rueda desde el arranque */
    int32_t vueltas_ent[ENC_N]; /* P6b: el mismo giro sin perder precision: */
    float vuelta_rad[ENC_N];    /* vueltas enteras mas el giro dentro de la vuelta */
    uint32_t rechazadas[ENC_N];
    uint32_t resincronizadas[ENC_N];
    uint32_t sin_ronda;    /* activaciones de T_ctrl que no vieron una ronda nueva */
    uint32_t perdidas_ulp; /* veces que el ULP dejo de publicar 2 ms */
} enc_estado_t;
void encoders_estado(enc_estado_t *e);

/* Rango de cada encoder (mV de 0 y 360 grados) del robot elegido. */
void encoders_rango(int i, uint16_t *mv_min, uint16_t *mv_max);
/* Canal del ADC1 de cada encoder. */
int encoders_canal(int i);
/* Tamano del programa del ULP, en bytes. */
uint32_t encoders_tam_programa(void);

#ifdef __cplusplus
}
#endif
