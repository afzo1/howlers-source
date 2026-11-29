/*
 * Striker v3 - IMU TM151 para el codigo en C (P4c).
 *
 * Envuelve Tm151Imu (components/sensors/tm151) con la UART del robot elegido
 * en menuconfig. Sin robot no se toca la UART.
 * La TM151 de Striker 1 envia sola ~90 muestras crudas por segundo; T_imu las
 * lee sin esperar y el rumbo sale de integrar su giroscopio z (D34): su
 * magnetometro mide el campo de los motores y el rumbo de la IMU no sirve.
 * Quien llama que:
 *   app_main:     imu_iniciar(), antes de crear las tareas (Core 0: la
 *                 interrupcion de la UART queda en ese nucleo y no retrasa a
 *                 T_ctrl, en el Core 1).
 *   T_imu:        imu_ciclo(), cada IMU_PERIODO_MS: lee lo que llego y publica
 *                 la muestra en mb_imu.
 *   T_supervisor: imu_al_dia() (guarda de sensores), imu_edad_ms() (falla de
 *                 sensores a los 500 ms sin IMU en movimiento) e
 *                 imu_simular_muda().
 *   Consola:      imu_estado().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "medicion.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMU_PERIODO_MS 10       /* periodo de T_imu (Entrega 1) */
#define IMU_EDAD_MAX_MS 50      /* guarda: muestra de hace 50 ms o menos (~4 muestras) */
#define IMU_NUNCA UINT32_MAX    /* imu_edad_ms() si nunca llego una muestra */

/* Core 0, una vez. false si habia robot y la UART no abrio (imu_error). */
bool imu_iniciar(void);
bool imu_hay(void); /* hay robot con TM151 */
bool imu_inicio_ok(void);
const char *imu_error(void);
uint32_t imu_periodo_ms(void);

/* T_imu. liberacion_us: instante (esp_timer) en que debia activarse. */
void imu_ciclo(int64_t liberacion_us);

/* La ultima muestra cruda tiene a lo sumo IMU_EDAD_MAX_MS. */
bool imu_al_dia(void);
/* Milisegundos desde la ultima muestra cruda; IMU_NUNCA si no hubo. */
uint32_t imu_edad_ms(void);

/* Prueba: con muda, T_imu descarta lo que llega de la TM151 y no le pide nada
 * (como si la IMU no enviara datos). */
void imu_simular_muda(bool muda);
bool imu_muda(void);

typedef struct {
    bool hay;
    bool inicio_ok;
    bool muda;
    int puerto;
    int tx;
    int rx;
    uint32_t baudios;
    uint32_t periodo_ms;
    bool hay_muestra;       /* llego al menos una muestra cruda */
    uint32_t primera_ms;    /* ms del arranque a la primera muestra */
    uint32_t edad_ms;       /* de la ultima muestra */
    float rumbo_gr;         /* integrado con el giroscopio, [-180, 180); crece en sentido antihorario visto desde arriba */
    float giro_gr_s;        /* giroscopio z sin el sesgo */
    float sesgo_gr_s;       /* sesgo del giroscopio z, medido con el robot quieto */
    bool sesgo_ok;          /* ya se midio el sesgo */
    bool quieto;            /* el robot esta quieto (giro bajo 1 grado/s por 0,5 s) */
    float alabeo_gr;        /* del acelerometro */
    float cabeceo_gr;
    float acel_g[3];        /* acelerometro, ultima muestra, como fuerza especifica (+1 g en z, quieto) */
    float mag_modulo;       /* modulo del campo magnetico (1 = el de la Tierra) */
    uint32_t marca_us;      /* reloj de la IMU en la ultima muestra */
    uint16_t de_id;         /* identificador de la IMU */
    bool hay_estado;        /* llego una trama de estado */
    float temperatura_c;
    uint16_t frecuencia_hz; /* muestreo interno de la TM151 */
    /* Contadores desde el arranque. */
    uint32_t ciclos;        /* ciclos de T_imu */
    uint32_t bytes;
    uint32_t crudas;        /* muestras crudas nuevas */
    uint32_t estados;       /* tramas de estado */
    uint32_t rpy;           /* tramas de angulos (no se usan) */
    uint32_t otras;         /* otras tramas validas */
    uint32_t crc_malo;
    uint32_t descartados;   /* bytes fuera de una trama valida */
    uint32_t repetidas;     /* muestra con la marca de tiempo de la anterior */
    uint32_t huecos;        /* mas de 250 ms entre dos muestras: no se integra */
    uint32_t reinicios;     /* el reloj de la IMU volvio atras: la TM151 se reinicio */
    uint32_t pedidos;       /* pedidos de muestras porque no llegaban */
    uint32_t mudas;         /* ciclos con la IMU simulada muda */
    const char *ultimo_error; /* "" si no hubo */
    uint32_t ultimo_error_ms; /* ms del arranque */
} imu_estado_t;
void imu_estado(imu_estado_t *e);

/* Sus medidores (g_med_imu_inicio, g_med_imu_dt y g_med_imu_cpu) estan en
 * medicion.h; los escribe T_imu. */

#ifdef __cplusplus
}
#endif
