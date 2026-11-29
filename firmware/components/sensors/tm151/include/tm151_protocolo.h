/*
 * tm151 (driver canonico de Striker v3): tramas del protocolo EasyProfile de
 * la IMU TM151 (Syd Dynamics).
 *
 * La TM151 responde a solicitudes y, como la de Striker 1, puede enviar datos
 * por su cuenta (crudos y de estado, ~90 tramas por segundo de cada uno).
 * Cada trama es
 *     AA 55 | largo (1 B) | carga (largo B) | CRC-16 Modbus (2 B, el byte bajo primero)
 * y el CRC se calcula sobre el largo y la carga (EasyProtocol.c de
 * v1_striker1, EasyProtocol_CreateOutputPackage y Checksum_Generate).
 * La carga empieza con un encabezado de 32 bits: cmd (7 bits), qos (3),
 * fromId (11) y toId (11), desde el bit menos significativo.
 *
 *  - Pedido de angulos (EP_CMD_REQUEST_ = 12, pide EP_CMD_RPY_ = 35, del host
 *    al broadcast): 13 B, con la carga 0C 08 00 00 23 00 00 00.
 *  - Respuesta (EP_CMD_RPY_): 25 B; la carga (20 B) es el encabezado, la
 *    marca de tiempo de la IMU (us, 32 bits) y alabeo, cabeceo y rumbo
 *    (float de 32 bits, en grados).
 *  - Datos crudos (EP_CMD_Raw_GYRO_ACC_MAG_ = 41): 49 B; la carga (44 B) es el
 *    encabezado, la marca de tiempo y giroscopio (rad/s), acelerometro (g) y
 *    magnetometro (1 = campo de la Tierra), tres float de cada uno.
 *  - Estado (EP_CMD_STATUS_ = 22): 21 B; la carga (16 B) es el encabezado, la
 *    marca de tiempo, la temperatura (float, grados C), la frecuencia interna
 *    de muestreo (uint16, Hz) y el estado del sistema (uint16).
 *
 * Para el flujo continuo sirve tm151_lector_t: recibe los bytes uno a uno y
 * entrega cada trama valida apenas llega su ultimo byte.
 *
 * Mismo resultado que la biblioteca del fabricante (v1_striker1), sin su
 * memoria dinamica ni su cola interna: se compara byte a byte en la PC
 * (test/prueba_protocolo.c). C puro y sin ESP-IDF.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TM151_CABECERA_1     0xAAu
#define TM151_CABECERA_2     0x55u
#define TM151_CMD_PEDIDO     12u /* EP_CMD_REQUEST_ */
#define TM151_CMD_ESTADO     22u /* EP_CMD_STATUS_ */
#define TM151_CMD_RPY        35u /* EP_CMD_RPY_ */
#define TM151_CMD_CRUDO      41u /* EP_CMD_Raw_GYRO_ACC_MAG_ */
#define TM151_ID_BROADCAST   0u  /* EP_ID_BROADCAST_: cualquier IMU responde */
#define TM151_ID_HOST        2u  /* EP_ID_HOST_: quien pide (global_SysShortId) */
#define TM151_CARGA_MAX      70u /* MAX_PAYLOAD_SIZE_ de EasyProtocol */
#define TM151_CARGA_RPY      20u
#define TM151_CARGA_CRUDO    44u
#define TM151_CARGA_ESTADO   16u
#define TM151_LARGO_PEDIDO   13u /* 3 + 8 + 2 */
#define TM151_LARGO_RPY      25u /* 3 + 20 + 2 */
#define TM151_LARGO_CRUDO    49u /* 3 + 44 + 2 */
#define TM151_TRAMA_MAX      (3u + TM151_CARGA_MAX + 2u)

typedef struct {
    uint32_t marca_us; /* timeStamp: reloj de la IMU, en us (da la vuelta cada ~71 min) */
    float alabeo_gr;   /* roll */
    float cabeceo_gr;  /* pitch */
    float rumbo_gr;    /* yaw (heading) */
    uint8_t qos;       /* qos del encabezado (solo en algunos modelos) */
    uint16_t de_id;    /* fromId: identificador corto de la IMU */
    uint16_t para_id;  /* toId */
} tm151_rpy_t;

typedef enum {
    TM151_OK = 0,
    TM151_INCOMPLETA,   /* hay cabecera, pero faltan bytes de la trama */
    TM151_SIN_CABECERA, /* no aparece AA 55 */
    TM151_CRC_MALO,     /* trama completa con un CRC que no coincide */
    TM151_OTRA_TRAMA,   /* trama valida, pero no es una respuesta de angulos de 20 B */
} tm151_resultado_t;

typedef struct {
    uint32_t marca_us;    /* reloj de la IMU, en us */
    float giro_rad_s[3];  /* giroscopio x, y, z */
    float acel_g[3];      /* acelerometro x, y, z */
    float mag[3];         /* magnetometro x, y, z (1 = campo de la Tierra) */
} tm151_crudo_t;

typedef struct {
    uint32_t marca_us;
    float temperatura_c;
    uint16_t frecuencia_hz; /* updateRate: muestreo interno */
    uint16_t estado;        /* sysState (qos en los 3 bits bajos) */
} tm151_estado_t;

/* Lector de tramas para el flujo continuo. Guarda a lo sumo una trama. */
typedef struct {
    uint8_t buf[TM151_TRAMA_MAX];
    uint8_t n;            /* bytes guardados de la trama en curso */
    uint32_t tramas;      /* tramas validas entregadas */
    uint32_t crc_malo;    /* tramas completas con CRC malo */
    uint32_t descartados; /* bytes que no formaron parte de una trama valida */
} tm151_lector_t;

/* Una trama valida. carga apunta dentro del lector: vale hasta el proximo byte. */
typedef struct {
    uint8_t cmd;          /* comando del encabezado (7 bits) */
    uint16_t de_id;       /* fromId */
    const uint8_t *carga; /* empieza con el encabezado de 32 bits */
    uint8_t largo;        /* bytes de la carga */
} tm151_trama_t;

/* CRC-16 Modbus (polinomio 0xA001 reflejado, valor inicial 0xFFFF). */
uint16_t tm151_crc16(const uint8_t *datos, size_t n);

/* Arma en buf el pedido del dato cmd (TM151_CMD_RPY, TM151_CMD_CRUDO...).
 * Devuelve su largo (TM151_LARGO_PEDIDO). */
size_t tm151_armar_pedido(uint8_t buf[TM151_LARGO_PEDIDO], uint8_t cmd);

/* Arma en buf el pedido de angulos. Devuelve su largo (TM151_LARGO_PEDIDO). */
size_t tm151_armar_pedido_rpy(uint8_t buf[TM151_LARGO_PEDIDO]);

void tm151_lector_iniciar(tm151_lector_t *l);

/*
 * Agrega un byte al lector. Devuelve true si con el se completo una trama con
 * CRC valido, y la deja en *t. Busca la cabecera AA 55 y descarta un largo de
 * 0 o mayor que TM151_CARGA_MAX. Si el CRC no coincide, descarta solo el
 * primer byte y sigue buscando en los que ya tenia: una trama buena que
 * empiece dentro de la mala no se pierde.
 */
bool tm151_lector_byte(tm151_lector_t *l, uint8_t b, tm151_trama_t *t);

/* Decodifican la carga de una trama. false si el comando o el largo no son
 * los de ese dato. */
bool tm151_leer_crudo(const tm151_trama_t *t, tm151_crudo_t *c);
bool tm151_leer_estado(const tm151_trama_t *t, tm151_estado_t *e);

/*
 * Busca en buf[0..n) la primera trama que empiece con AA 55 y la revisa.
 *  - TM151_OK: trama de angulos valida; la decodifica en *rpy.
 *  - TM151_INCOMPLETA: la cabecera esta en *inicio y faltan *faltan bytes
 *    (si todavia no llego el byte del largo, los de una respuesta de angulos).
 *  - TM151_CRC_MALO o TM151_OTRA_TRAMA: trama completa en *inicio que no sirve.
 *  - TM151_SIN_CABECERA: no hay AA 55 (si el ultimo byte es AA, *inicio lo
 *    senala y *faltan = 1: puede ser el principio de una trama).
 * inicio, faltan y rpy pueden ser NULL si no interesan.
 */
tm151_resultado_t tm151_buscar_rpy(const uint8_t *buf, size_t n, tm151_rpy_t *rpy, size_t *inicio, size_t *faltan);

/* Texto corto del resultado, para la consola. */
const char *tm151_resultado_texto(tm151_resultado_t r);

#ifdef __cplusplus
}
#endif
