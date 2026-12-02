/*
 * Striker v3 - protocolo UDP/JSON con la PC (plan de la Entrega 2, 6.1;
 * documento: docs/striker_v3/05_protocolo_udp.md).
 *
 * Un objeto JSON plano por datagrama, de 512 B como maximo. El robot escucha
 * en el puerto 12345 y envia la telemetria al puerto 12346 de la PC.
 *
 * Este modulo no usa ESP-IDF ni memoria dinamica: se compila y se prueba en
 * la PC con test/probar_en_pc.sh. Aqui se revisan el tipo de cada campo y los
 * rangos que no dependen del robot; los limites de RobotConfig (velocidad,
 * largo, radio, potencia) los revisan T_supervisor y T_nav.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_MAX_DATAGRAMA 512
#define PROTO_MAX_TEXTO     16 /* textos cortos: "t", "m", "tipo" y nombres de campo */
#define PROTO_MAX_PUNTOS    20 /* ruta por puntos: caben en 512 B con 2 decimales */
#define PROTO_LIM_DEFECTO   50 /* limite de potencia (%) si "vel" o "ruta" no traen "lim" */

typedef enum {
    MSG_DESCONOCIDO = 0,
    MSG_LATIDO,   /* {"t":"hb","seq":81} */
    MSG_MODO,     /* {"t":"modo","m":"teleop","seq":5} */
    MSG_PARAR,    /* {"t":"parar"} */
    MSG_REARMAR,  /* {"t":"rearmar"} */
    MSG_VEL,      /* {"t":"vel","vx":0.2,"vy":0,"w":0,"lim":50} (P6a) */
    MSG_RUTA,     /* {"t":"ruta","tipo":"recta","L":1.5,"rumbo":0,"v":0.3,"lim":50} (P6a) */
    MSG_AUTOTUNE, /* {"t":"autotune","ip":"192.168.1.10","puerto":8888} (P6a) */
} tipo_msg_t;

typedef enum {
    PROTO_OK = 0,
    PROTO_ERR_LARGO,    /* vacio o de mas de 512 B */
    PROTO_ERR_JSON,     /* no es un objeto JSON valido */
    PROTO_ERR_SIN_TIPO, /* falta el campo "t" */
    PROTO_ERR_TIPO,     /* "t" desconocido */
    PROTO_ERR_CAMPO,    /* un campo falta, se repite o tiene un valor no valido */
} proto_err_t;

typedef enum {
    PROTO_RUTA_NINGUNA = 0,
    PROTO_RUTA_RECTA,   /* "L" y "v"; "rumbo" (0) */
    PROTO_RUTA_CIRCULO, /* "R" y "v"; "horario" (false) y "vueltas" (1) */
    PROTO_RUTA_OCHO,    /* "R" y "v"; "vueltas" (1) */
    PROTO_RUTA_PUNTOS,  /* "pts": [[x, y, theta, t], ...], de 2 a PROTO_MAX_PUNTOS */
} proto_ruta_t;

typedef struct {
    tipo_msg_t tipo;
    bool con_seq;
    uint32_t seq;
    char modo[PROTO_MAX_TEXTO];  /* MSG_MODO: idle, teleop, ruta, autotune o calibracion */
    char campo[PROTO_MAX_TEXTO]; /* con PROTO_ERR_CAMPO: el primer campo que falta o no sirve */

    /* MSG_VEL: velocidad del cuerpo (m/s y rad/s). */
    float vx, vy, w;
    /* MSG_VEL y MSG_RUTA: limite de potencia en % (1 a 100; PROTO_LIM_DEFECTO si
     * no viene). MSG_AUTOTUNE: 0 si no viene (el de siempre). */
    int lim;

    /* MSG_RUTA */
    proto_ruta_t ruta;
    float largo_m;   /* recta */
    float rumbo_rad; /* recta */
    float radio_m;   /* circulo y ocho */
    float v_m_s;     /* recta, circulo y ocho */
    bool horario;    /* circulo */
    int vueltas;     /* circulo y ocho: 1 a 255 */
    int num_puntos;
    float puntos[PROTO_MAX_PUNTOS][4]; /* x (m), y (m), theta (rad), t (s) */

    /* MSG_AUTOTUNE */
    uint32_t ip;     /* IP del servidor en el orden de la red (el primer numero en el byte bajo) */
    uint16_t puerto; /* 0 si no viene: el de menuconfig */
    float escala;    /* 1 si no viene */
    bool solo_datos; /* false si no viene */
} mensaje_t;

/* Interpreta un datagrama. Aunque devuelva un error, m->con_seq y m->seq
 * quedan llenos si se alcanzaron a leer (para responder con el mismo seq). */
proto_err_t proto_parsear(const char *datos, size_t largo, mensaje_t *m);

/* Texto corto (ASCII) de un error, para el campo "err" de la respuesta. */
const char *proto_error_texto(proto_err_t e);

/* {"t":"ack","seq":N,"ok":true,"err":""}. Sin seq si con_seq es false.
 * Devuelve lo mismo que snprintf. */
int proto_ack(char *out, size_t cap, bool con_seq, uint32_t seq, bool ok, const char *err);

/* {"t":"tel","ms":...,"modo":"...","x":...,"y":...,"th":...,"xr":...,"yr":...,"thr":...,"thi":...,"tho":...,
 *  "falla":"...","fin":"..."}. pose = x, y, theta, x_ref, y_ref, theta_ref, rumbo de la IMU y rumbo de
 * las ruedas; fin = resultado de la ultima ruta ("" si no hay). Devuelve lo mismo que snprintf. */
int proto_tel(char *out, size_t cap, uint32_t ms, const char *modo, const char *falla, const char *fin,
              const float pose[8]);

#ifdef __cplusplus
}
#endif
