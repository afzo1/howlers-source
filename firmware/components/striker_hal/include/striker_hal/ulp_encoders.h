/*
 * striker_hal - encoders AS5600 leidos por el ULP-RISC-V y vigilante del lazo
 * (P4b). Diseno: docs/striker_v3/04_memoria_ulp.md, seccion 4.8.
 *
 * El ULP es el unico dueno del ADC1: lee los 3 encoders en cada ronda (250 us)
 * y publica la ronda en la memoria RTC lenta con un seqlock. La CPU nunca toca
 * el ADC: ulp_enc_leer() copia la ultima ronda sin bloquear (lo usa T_ctrl).
 * Con los motores armados, el ULP vigila el latido de T_ctrl: a los 60 ms sin
 * latido avisa con una interrupcion (Core 0) y, si nadie confirma el aviso en
 * 100 ms mas, reinicia el chip.
 *
 * Quien llama que:
 *   app_main (Core 0):  ulp_enc_iniciar() una vez, antes de crear las tareas.
 *   T_ctrl (Core 1):    ulp_enc_leer(), ulp_enc_mv() y ulp_enc_latido(), en IRAM.
 *   T_supervisor:       ulp_enc_vigilancia(), ulp_enc_confirmar() y
 *                       ulp_enc_calibrar() cada 10 s.
 *   Consola:            ulp_enc_diag().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ULP_ENC_N 3

typedef struct {
    uint8_t canal[ULP_ENC_N]; /* canales del ADC1 (GPIO 5, 6 y 7 = canales 4, 5 y 6 en el S3) */
    uint32_t ronda_us;        /* periodo de la ronda: 250 (si las conversiones no caben, pasa a 500) */
    uint32_t aviso_ms;        /* sin latido de T_ctrl con motores armados: aviso (60) */
    uint32_t reinicio_ms;     /* sin confirmacion despues del aviso: reinicio del chip (100) */
} ulp_enc_cfg_t;

/* Una ronda del ULP, copiada de forma coherente. */
typedef struct {
    uint32_t ronda;               /* contador de rondas */
    uint32_t ccount;              /* ciclos del ULP al empezar la ronda */
    uint16_t crudo[ULP_ENC_N];    /* ADC1 de 12 bits */
    uint16_t invalidos;           /* bit i = lectura fallida del encoder i */
} ulp_enc_muestra_t;

/* Lo que dejo el vigilante antes de este arranque. */
typedef struct {
    bool reinicio_por_vigilante; /* el ULP reinicio el chip */
    uint32_t rondas_aviso;       /* rondas sin latido al avisar */
    uint32_t rondas_reinicio;    /* rondas sin latido al reiniciar */
    uint32_t ronda_us;           /* periodo de la ronda de entonces */
} ulp_enc_previo_t;

typedef struct {
    bool listo;               /* el ULP arranco */
    bool calibrado;           /* el reloj del ULP ya se midio contra el de la CPU */
    uint32_t ronda;
    uint32_t ronda_us;
    uint32_t ciclos_ronda;
    float mhz;                /* reloj del ULP (nominal 17,5 hasta calibrarlo) */
    uint32_t conv_ultimo;     /* ciclos del ULP de las 3 conversiones */
    uint32_t conv_max;
    uint32_t trabajo_max;     /* ciclos de una ronda sin la espera */
    uint32_t rondas_largas;
    uint32_t armado;          /* vigilancia activa */
    uint32_t alarmas;
    uint32_t confirmacion;
    uint32_t vig_estado;      /* 0 normal, 1 aviso, 2 confirmado, 3 reiniciando */
    uint32_t vig_sin_latido;
    uint32_t vig_rondas_aviso;
    uint32_t limite_aviso;    /* en rondas */
    uint32_t limite_reinicio;
    uint32_t reintentos;      /* lecturas del seqlock que se repitieron */
    uint32_t fallidas;        /* lecturas sin copia coherente despues de 3 intentos */
} ulp_enc_diag_t;

/* Core 0, una vez, antes de crear las tareas. Detiene el ULP si seguia
 * corriendo (despues de un reinicio por software el ULP no se reinicia), copia
 * lo que dejo el vigilante en previo (puede ser NULL), toma el ADC1 en modo
 * ULP con los 3 canales a 12 dB y su calibracion, arma la tabla crudo -> mV,
 * carga el programa y lo arranca. */
esp_err_t ulp_enc_iniciar(const ulp_enc_cfg_t *cfg, ulp_enc_previo_t *previo);
bool ulp_enc_listo(void);

/* Avisos del ULP a la CPU. Las dos funciones corren dentro de la interrupcion
 * (deben estar en IRAM y no bloquear). Registrar desde el Core 0. */
esp_err_t ulp_enc_registrar_avisos(void (*al_aviso)(void), void (*al_error)(void));

/* IRAM, sin bloquear: la ultima ronda (seqlock, hasta 3 intentos). false si
 * no se logro una copia coherente (se cuenta en fallidas). */
bool ulp_enc_leer(ulp_enc_muestra_t *m);
/* T_ctrl (IRAM): contador de rondas del ULP, sin seqlock. Si avanza, el
 * ULP esta vivo aunque la ultima lectura coherente haya fallado. */
uint32_t ulp_enc_ronda(void);

/* IRAM: mV calibrados del encoder i para un valor crudo (tabla con
 * interpolacion lineal cada 64 cuentas). */
uint16_t ulp_enc_mv(int i, uint16_t crudo);

/* IRAM: microsegundos del ULP entre dos valores de ccount. */
float ulp_enc_us(uint32_t ciclos_ulp);

/* IRAM: T_ctrl lo llama en cada activacion. */
void ulp_enc_latido(void);

/* Vigilancia: activa solo con los motores armados (T_supervisor). */
void ulp_enc_vigilancia(bool activa);
/* Confirma el ultimo aviso: el ULP ya no reinicia el chip. */
void ulp_enc_confirmar(void);
uint32_t ulp_enc_alarmas(void);

/* Calibra el reloj del ULP con el de la CPU (esp_timer): cada llamada anota
 * una ronda y, si la anterior tiene mas de 100 ms, calcula los MHz y ajusta
 * los ciclos de la ronda. La primera vez, si las conversiones no caben en la
 * ronda, la alarga a 500 us. Devuelve true si calibro. */
bool ulp_enc_calibrar(void);

void ulp_enc_diag(ulp_enc_diag_t *d);

#ifdef __cplusplus
}
#endif
