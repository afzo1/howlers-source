/*
 * Striker v3 - mensajes del protocolo del servidor de autotuning (P5b).
 * Ver autotune_client.h. Sin ESP-IDF: se prueba en la PC.
 */
#include <string.h>

#include "autotune_client.h"

uint32_t at_crc32(const void *datos, size_t n)
{
    const uint8_t *p = (const uint8_t *)datos;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static void poner_cabecera(uint8_t *b, uint8_t tipo, uint16_t largo, uint32_t crc)
{
    b[0] = tipo;
    b[1] = AT_VERSION;
    memcpy(&b[2], &largo, 2); /* little-endian, como el ESP32-S3 y la PC */
    memcpy(&b[4], &crc, 4);
}

size_t at_armar_lote(uint8_t *buf, size_t cap, uint16_t secuencia, const void *muestras, uint16_t n)
{
    if (n == 0 || n > AT_LOTE_MAX) {
        return 0;
    }
    const size_t contenido = 4u + (size_t)n * AT_MUESTRA;
    if (cap < AT_CABECERA + contenido) {
        return 0;
    }
    uint8_t *c = buf + AT_CABECERA;
    memcpy(&c[0], &n, 2);
    memcpy(&c[2], &secuencia, 2);
    memcpy(&c[4], muestras, (size_t)n * AT_MUESTRA);
    poner_cabecera(buf, AT_DATA_BATCH, (uint16_t)contenido, at_crc32(c, contenido));
    return AT_CABECERA + contenido;
}

void at_armar_pedido(uint8_t buf[AT_CABECERA])
{
    poner_cabecera(buf, AT_INFERENCE_REQUEST, 0, 0);
}

void at_leer_cabecera(const uint8_t buf[AT_CABECERA], at_cabecera_t *c)
{
    c->tipo = buf[0];
    c->version = buf[1];
    memcpy(&c->largo, &buf[2], 2);
    memcpy(&c->crc, &buf[4], 4);
}

bool at_leer_respuesta(const at_cabecera_t *c, const uint8_t *contenido, at_respuesta_t *r)
{
    if (c->tipo != AT_PID_RESPONSE || c->largo != AT_RESPUESTA || at_crc32(contenido, AT_RESPUESTA) != c->crc) {
        return false;
    }
    memcpy(r->kp, &contenido[0], 12);
    memcpy(r->ki, &contenido[12], 12);
    memcpy(r->kd, &contenido[24], 12);
    r->iteracion = contenido[36];
    r->convergio = contenido[37];
    return true;
}
