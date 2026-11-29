/*
 * Striker v3 - IMU TM151 para el codigo en C (P4c).
 *
 * Envuelve Tm151Imu (components/sensors/tm151) con la UART del robot elegido
 * en menuconfig. Sin robot no se toca la UART.
 * Quien llama que:
 *   app_main:     imu_iniciar(), antes de crear las tareas (Core 0: la
 *                 interrupcion de la UART queda en ese nucleo y no retrasa a
 *                 T_ctrl, en el Core 1).
 *   T_imu:        imu_ciclo(), una vez por periodo: pide los angulos, espera
 *                 la respuesta y publica la muestra en mb_imu.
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

#define IMU_NUNCA UINT32_MAX /* imu_edad_ms() si nunca respondio */

/* Core 0, una vez. false si habia robot y la UART no abrio (imu_error). */
bool imu_iniciar(void);
bool imu_hay(void); /* hay robot con TM151 */
bool imu_inicio_ok(void);
const char *imu_error(void);
uint32_t imu_periodo_ms(void); /* periodo de T_imu (menuconfig: 10 o 20 ms) */

/* T_imu. liberacion_us: instante (esp_timer) en que debia activarse. */
void imu_ciclo(int64_t liberacion_us);

/* La ultima respuesta valida tiene a lo sumo 2,5 periodos (25 ms con 10 ms). */
bool imu_al_dia(void);
/* Milisegundos desde la ultima respuesta valida; IMU_NUNCA si no hubo. */
uint32_t imu_edad_ms(void);

/* Prueba: con muda, T_imu no envia el pedido y la espera vence (como si la
 * IMU no respondiera). */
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
    uint32_t espera_ms;     /* espera maxima de cada respuesta */
    bool hay_respuesta;     /* respondio al menos una vez */
    uint32_t primera_ms;    /* ms del arranque a la primera respuesta */
    uint32_t edad_ms;       /* de la ultima respuesta valida */
    float rumbo_gr;         /* ultima respuesta valida, con el sentido de la TM151 */
    float alabeo_gr;
    float cabeceo_gr;
    float giro_gr_s;        /* velocidad de giro, de dos respuestas seguidas */
    uint32_t marca_us;      /* reloj de la IMU en esa respuesta */
    uint8_t qos;
    uint16_t de_id;
    /* Contadores desde el arranque. */
    uint32_t pedidos;       /* transacciones (con o sin pedido) */
    uint32_t respuestas;    /* respuestas de angulos validas */
    uint32_t sin_respuesta; /* no llego ningun byte */
    uint32_t incompletas;   /* llego una parte */
    uint32_t crc_malo;
    uint32_t otras;         /* otra trama, bytes sin cabecera o angulo no finito */
    uint32_t corridas;      /* la cabecera llego corrida y se leyo lo que faltaba */
    uint32_t repetidas;     /* misma marca de tiempo que la anterior: la IMU no tenia dato nuevo */
    uint32_t mudas;         /* transacciones sin pedido (imu muda) */
    const char *ultimo_error; /* "" si no hubo */
    uint32_t ultimo_error_ms; /* ms del arranque */
} imu_estado_t;
void imu_estado(imu_estado_t *e);

/* Sus medidores (g_med_imu_inicio, g_med_imu_resp y g_med_imu_cpu) estan en
 * medicion.h; los escribe T_imu. */

#ifdef __cplusplus
}
#endif
