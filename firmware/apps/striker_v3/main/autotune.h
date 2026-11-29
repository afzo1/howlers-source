/*
 * Striker v3 - T_autotune: cliente del servidor de autotuning (P5b, D38).
 *
 * T_supervisor dirige la sesion; T_autotune (Core 0, prioridad 10) habla con
 * python_server.py (o data_logger_server.py) por TCP con autotune_client:
 *  - autotune_conectar(): abre el socket y avisa AT_EV_CONECTADO o
 *    AT_EV_NO_CONECTO.
 *  - Mientras esta conectado, vacia sb_autotune (las muestras de 64 B que pone
 *    T_ctrl cada ms) y manda lotes de 100.
 *  - autotune_fin_corrida(): termino una pasada. Manda las muestras que
 *    quedan; con "solo datos", cierra y avisa AT_EV_DATOS_LISTOS; si no, pide
 *    la inferencia y espera la respuesta (30 s): AT_EV_GANANCIAS (las lee
 *    autotune_resultado()) o AT_EV_FALLO.
 *  - autotune_cerrar(): corta lo que este haciendo (en 200 ms como mucho) y
 *    cierra el socket.
 * Cada aviso llega a T_supervisor como CMD_AUTOTUNE_EVENTO con el numero de
 * sesion: los de una sesion vieja se descartan.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "autotune_client.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AT_EV_CONECTADO = 0,
    AT_EV_NO_CONECTO,
    AT_EV_GANANCIAS,
    AT_EV_DATOS_LISTOS,
    AT_EV_FALLO, /* valor: at_error_t */
} at_evento_t;

typedef enum {
    AT_ERR_NINGUNO = 0,
    AT_ERR_ENVIO,     /* no se pudo mandar un lote o el pedido */
    AT_ERR_RESPUESTA, /* respuesta mala o el servidor cerro */
    AT_ERR_PLAZO,     /* no llego la respuesta en 30 s */
} at_error_t;

typedef struct {
    bool conectado;
    uint32_t sesion;
    uint32_t lotes;     /* lotes enviados en la sesion */
    uint32_t muestras;  /* muestras enviadas en la sesion */
    uint32_t pedidos;   /* pedidos de inferencia */
    uint8_t ultimo_error; /* at_error_t */
} at_estado_t;

void autotune_conectar(uint32_t sesion, uint32_t ip, uint16_t puerto, bool solo_datos);
void autotune_fin_corrida(uint32_t sesion);
void autotune_cerrar(void);

/* Ultima respuesta del servidor (la lee T_supervisor con AT_EV_GANANCIAS). */
bool autotune_resultado(uint32_t sesion, at_respuesta_t *r);
void autotune_estado(at_estado_t *e);
const char *autotune_texto_error(uint8_t e);

/* Cuerpo de T_autotune (tareas.c). */
void autotune_tarea(void *arg);

#ifdef __cplusplus
}
#endif
