/*
 * Striker v3 - red: WiFi en modo estacion, T_net (ordenes y latidos por UDP)
 * y T_telemetry (tramas hacia la PC).
 *
 * La red, la clave y la IP de la PC se ponen con "idf.py menuconfig", en el
 * menu "Striker v3: red WiFi". Quedan en el archivo sdkconfig de la app, que
 * git ignora: nunca se suben al repositorio.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "mensajes.h"

typedef struct {
    bool configurada;          /* hay nombre de red en menuconfig */
    bool iniciada;             /* el WiFi arranco sin errores */
    bool conectada;            /* conectada y con IP */
    uint32_t ip_placa;         /* orden de red */
    uint32_t conexiones;       /* veces que obtuvo IP */
    uint32_t desconexiones;
    uint16_t ultimo_motivo;    /* motivo de la ultima desconexion (wifi_err_reason_t) */
    uint32_t ip_filtro;        /* 0 = acepta cualquier PC */
    bool filtro_invalido;      /* la IP de menuconfig no se pudo leer */
    uint32_t ip_pc;            /* ultimo remitente valido (orden de red); 0 = ninguno */
    uint16_t puerto_pc;
    uint32_t datagramas;       /* todos los recibidos */
    uint32_t latidos;
    uint32_t latidos_perdidos; /* huecos en la secuencia (seq) */
    uint32_t seq_reiniciado;   /* el seq volvio a empezar (se reinicio el script) */
    uint32_t invalidos;        /* JSON o campos no validos */
    uint32_t rechazados_ip;    /* de una IP distinta a la del filtro */
    uint32_t sin_soporte;      /* tipos sin soporte (desde P6a no queda ninguno) */
    uint32_t cola_llena;
    uint32_t acks;             /* respuestas enviadas */
    bool hay_seq;
    uint32_t ultimo_seq;
    int64_t t_ultimo_latido_us;
    uint32_t intervalos;       /* entre latidos seguidos, sin contar pausas de 300 ms o mas */
    uint64_t intervalo_suma_us;
    uint32_t intervalo_min_us;
    uint32_t intervalo_max_us;
    uint32_t pausas;           /* intervalos de 300 ms o mas (el enlace se perdio) */
    uint32_t tel_enviadas;
    uint32_t tel_fallidas;
} estado_red_t;

/* Cuerpos de T_net y T_telemetry; arg = su tarea_info_t. */
void tarea_net(void *arg);
void tarea_telemetria(void *arg);

/* Responde a una orden de la PC con {"t":"ack",...}. La llama T_supervisor. */
void red_responder(const comando_t *c, bool ok, const char *err);

/* Copia de los contadores, y su reinicio (comando "red reset"). */
void red_estado(estado_red_t *e);
void red_reiniciar_contadores(void);

/* Intensidad de la senal y canal de la red actual. false si no hay conexion. */
bool red_rssi(int *rssi, int *canal);

/* Escribe una IP (orden de red) como texto "a.b.c.d". */
void red_ip_texto(uint32_t ip, char *buf, int cap);

/* Ruta por puntos que llego por la red (P6a): T_net la guarda con una version
 * (que viaja en comando_t.duracion_ms) y T_supervisor la copia. false si ya
 * llego otra despues (la version no coincide). */
bool red_puntos(uint32_t version, float pts[][4], int *n);
