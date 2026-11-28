/*
 * Striker v3 - protocolo UDP/JSON con la PC (plan de la Entrega 2, 6.1).
 *
 * Un objeto JSON plano por datagrama, de 512 B como maximo. El robot escucha
 * en el puerto 12345 y envia la telemetria al puerto 12346 de la PC.
 *
 * Este modulo no usa ESP-IDF ni memoria dinamica: se compila y se prueba en
 * la PC con test/probar_en_pc.sh.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_MAX_DATAGRAMA 512
#define PROTO_MAX_TEXTO     16 /* textos cortos: "t" y "m" */

typedef enum {
    MSG_DESCONOCIDO = 0,
    MSG_LATIDO,   /* {"t":"hb","seq":81} */
    MSG_MODO,     /* {"t":"modo","m":"teleop","seq":5} */
    MSG_PARAR,    /* {"t":"parar"} */
    MSG_REARMAR,  /* {"t":"rearmar"} */
    MSG_VEL,      /* teleoperacion: llega con P5/P6 */
    MSG_RUTA,     /* llega con P6 */
    MSG_AUTOTUNE, /* llega con P5 */
} tipo_msg_t;

typedef enum {
    PROTO_OK = 0,
    PROTO_ERR_LARGO,    /* vacio o de mas de 512 B */
    PROTO_ERR_JSON,     /* no es un objeto JSON valido */
    PROTO_ERR_SIN_TIPO, /* falta el campo "t" */
    PROTO_ERR_TIPO,     /* "t" desconocido */
    PROTO_ERR_CAMPO,    /* un campo falta, se repite o tiene un valor no valido */
} proto_err_t;

typedef struct {
    tipo_msg_t tipo;
    bool con_seq;
    uint32_t seq;
    char modo[PROTO_MAX_TEXTO]; /* MSG_MODO: idle, teleop, ruta, autotune o calibracion */
} mensaje_t;

/* Interpreta un datagrama. Aunque devuelva un error, m->con_seq y m->seq
 * quedan llenos si se alcanzaron a leer (para responder con el mismo seq). */
proto_err_t proto_parsear(const char *datos, size_t largo, mensaje_t *m);

/* Texto corto (ASCII) de un error, para el campo "err" de la respuesta. */
const char *proto_error_texto(proto_err_t e);

/* {"t":"ack","seq":N,"ok":true,"err":""}. Sin seq si con_seq es false.
 * Devuelve lo mismo que snprintf. */
int proto_ack(char *out, size_t cap, bool con_seq, uint32_t seq, bool ok, const char *err);

/* {"t":"tel","ms":...,"modo":"...","x":...,"y":...,"th":...,"xr":...,"yr":...,"thr":...,"falla":"..."}.
 * pose = x, y, theta, x_ref, y_ref, theta_ref. Devuelve lo mismo que snprintf. */
int proto_tel(char *out, size_t cap, uint32_t ms, const char *modo, const char *falla, const float pose[6]);

#ifdef __cplusplus
}
#endif
