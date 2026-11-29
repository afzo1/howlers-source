/*
 * Striker v3 - cliente del servidor de autotuning (P5b, D38).
 *
 * Habla el protocolo TCP binario de bench_pid_autotuning (telemetry.c) con
 * python_server.py y data_logger_server.py (puerto 8888), sin cambiarlo, para
 * usar los modelos LSTM tal como se entrenaron:
 *  - Cabecera de 8 B (<BBHI): tipo, version (1), largo del contenido y su
 *    CRC32 (el de zlib: polinomio 0xEDB88320).
 *  - DATA_BATCH (0x01): numero de muestras (u16), secuencia (u16) y las
 *    muestras de 64 B (<I15f): tiempo en ms, velocidad medida y consigna de
 *    R, L y B (rad/s) y los errores e(k), e(k-1) y e(k-2) de cada rueda.
 *  - INFERENCE_REQUEST (0x06): sin contenido. Fin de una pasada.
 *  - PID_RESPONSE (0x02): 38 B (<9fBB): Kp, Ki y Kd de R, L y B, iteracion y
 *    convergio.
 *  - ACK (0x03): lo manda data_logger_server.py por cada lote; se descarta.
 *
 * autotune_proto.c arma y lee los mensajes sin ESP-IDF (se prueba en la PC,
 * test/prueba_proto.c); autotune_socket.c los manda por un socket de lwIP.
 * Diferencias con telemetry.c, todas de robustez: los envios y las lecturas
 * siguen hasta completar el mensaje, la espera de la respuesta se puede cortar
 * y los ACK se saltan.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AT_VERSION 1
#define AT_CABECERA 8
#define AT_MUESTRA 64
#define AT_LOTE_MAX 100 /* muestras por lote, como TELEMETRY_SAMPLE_WINDOW */
#define AT_RESPUESTA 38

enum {
    AT_DATA_BATCH = 0x01,
    AT_PID_RESPONSE = 0x02,
    AT_ACK = 0x03,
    AT_ERROR = 0x04,
    AT_INFERENCE_REQUEST = 0x06,
};

typedef struct {
    uint8_t tipo;
    uint8_t version;
    uint16_t largo;
    uint32_t crc;
} at_cabecera_t;

typedef struct {
    float kp[3]; /* orden del banco: R, L, B */
    float ki[3];
    float kd[3];
    uint8_t iteracion;
    uint8_t convergio;
} at_respuesta_t;

/* ---------------- Protocolo (sin ESP-IDF) ---------------- */

/* CRC32 de zlib. */
uint32_t at_crc32(const void *datos, size_t n);

/* Arma un DATA_BATCH con n muestras de 64 B (1..AT_LOTE_MAX) en buf. Devuelve
 * los bytes a enviar (cabecera incluida) o 0 si no caben o n no vale. */
size_t at_armar_lote(uint8_t *buf, size_t cap, uint16_t secuencia, const void *muestras, uint16_t n);

/* Arma el INFERENCE_REQUEST (solo cabecera, contenido vacio y CRC 0). */
void at_armar_pedido(uint8_t buf[AT_CABECERA]);

/* Lee una cabecera. */
void at_leer_cabecera(const uint8_t buf[AT_CABECERA], at_cabecera_t *c);

/* Lee el contenido de un PID_RESPONSE. false si el largo o el CRC no
 * coinciden. */
bool at_leer_respuesta(const at_cabecera_t *c, const uint8_t *contenido, at_respuesta_t *r);

/* ---------------- Socket (ESP-IDF, lwIP) ---------------- */

/* Conecta con el servidor (ip en el orden de la red) y deja los envios con
 * espera maxima de envio_ms. Devuelve el socket o -1. */
int at_conectar(uint32_t ip, uint16_t puerto, uint32_t espera_ms, uint32_t envio_ms);

/* Manda n bytes completos. false si el socket falla o vence la espera. */
bool at_enviar(int s, const void *datos, size_t n);

/* Espera un PID_RESPONSE hasta espera_ms, saltando los ACK. Revisa *cortar
 * cada 200 ms. 0 = llego bien; -1 = error del socket o mensaje malo; -2 =
 * vencio la espera; -3 = se corto. */
int at_recibir_respuesta(int s, at_respuesta_t *r, uint32_t espera_ms, volatile bool *cortar);

/* Cierre en el acto (al cortar una sesion). */
void at_cerrar(int s);

/* Cierre ordenado al terminar: avisa el fin de los datos (FIN), descarta lo
 * que llegue (los ACK de data_logger_server.py) hasta que el servidor cierre o
 * pasen espera_ms, y cierra. Cerrar con datos sin leer hace que la pila TCP
 * mande un RST y el servidor pierda lo que aun no proceso. */
void at_cerrar_ordenado(int s, uint32_t espera_ms);

/* Lee sin esperar y descarta lo que el servidor haya mandado. El registrador de
 * datos contesta un acuse (ACK) por lote; si nadie los lee, a los 6 sin leer se
 * llena la cola de recepcion de lwIP (CONFIG_LWIP_TCP_RECVMBOX_SIZE) y el envio
 * avanza solo cada ~1,3 s. Descarta bytes sin mirar donde empieza cada mensaje:
 * solo sirve cuando no se espera respuesta (modo de solo datos). */
void at_descartar_entrada(int s);

#ifdef __cplusplus
}
#endif
