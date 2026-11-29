/*
 * tm151: tramas del protocolo EasyProfile (ver tm151_protocolo.h).
 */
#include "tm151_protocolo.h"

#include <stdbool.h>
#include <string.h>

static uint32_t leer_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static float leer_float_le(const uint8_t *p)
{
    uint32_t u = leer_le32(p);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static void escribir_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

uint16_t tm151_crc16(const uint8_t *datos, size_t n)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= datos[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0xA001u) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

size_t tm151_armar_pedido_rpy(uint8_t buf[TM151_LARGO_PEDIDO])
{
    /* Encabezado de Ep_Request: cmd = pedido, qos = 0, del host al broadcast. */
    const uint32_t encabezado = TM151_CMD_PEDIDO | (TM151_ID_HOST << 10) | (TM151_ID_BROADCAST << 21);
    buf[0] = TM151_CABECERA_1;
    buf[1] = TM151_CABECERA_2;
    buf[2] = 8; /* sizeof(Ep_Request) */
    escribir_le32(&buf[3], encabezado);
    buf[7] = TM151_CMD_RPY; /* cmdRequest */
    buf[8] = 0;             /* reserved[3] */
    buf[9] = 0;
    buf[10] = 0;
    uint16_t crc = tm151_crc16(&buf[2], 9); /* largo + carga */
    buf[11] = (uint8_t)crc;
    buf[12] = (uint8_t)(crc >> 8);
    return TM151_LARGO_PEDIDO;
}

static void decodificar(const uint8_t *carga, tm151_rpy_t *rpy)
{
    uint32_t encabezado = leer_le32(carga);
    rpy->qos = (uint8_t)((encabezado >> 7) & 0x7u);
    rpy->de_id = (uint16_t)((encabezado >> 10) & 0x7FFu);
    rpy->para_id = (uint16_t)((encabezado >> 21) & 0x7FFu);
    rpy->marca_us = leer_le32(carga + 4);
    rpy->alabeo_gr = leer_float_le(carga + 8);
    rpy->cabeceo_gr = leer_float_le(carga + 12);
    rpy->rumbo_gr = leer_float_le(carga + 16);
}

tm151_resultado_t tm151_buscar_rpy(const uint8_t *buf, size_t n, tm151_rpy_t *rpy, size_t *inicio, size_t *faltan)
{
    tm151_resultado_t primero = TM151_SIN_CABECERA; /* primera trama completa que no sirvio */
    size_t inicio_primero = 0;
    size_t i = 0;
    while (i + 1 < n) {
        if (buf[i] != TM151_CABECERA_1 || buf[i + 1] != TM151_CABECERA_2) {
            i++;
            continue;
        }
        if (i + 3 > n) { /* falta el byte del largo: se supone una respuesta de angulos */
            if (inicio) {
                *inicio = i;
            }
            if (faltan) {
                *faltan = TM151_LARGO_RPY - (n - i);
            }
            return TM151_INCOMPLETA;
        }
        size_t largo = buf[i + 2];
        if (largo == 0 || largo > TM151_CARGA_MAX) {
            i++; /* no era una cabecera: EasyProtocol sigue buscando desde el byte siguiente */
            continue;
        }
        size_t total = 3 + largo + 2;
        if (n - i < total) {
            if (inicio) {
                *inicio = i;
            }
            if (faltan) {
                *faltan = total - (n - i);
            }
            return TM151_INCOMPLETA;
        }
        const uint8_t *carga = &buf[i + 3];
        uint16_t recibido = (uint16_t)(buf[i + 3 + largo] | (buf[i + 4 + largo] << 8));
        tm151_resultado_t r;
        if (tm151_crc16(&buf[i + 2], largo + 1) != recibido) {
            r = TM151_CRC_MALO;
        } else if (largo != TM151_CARGA_RPY || (leer_le32(carga) & 0x7Fu) != TM151_CMD_RPY) {
            r = TM151_OTRA_TRAMA;
        } else {
            if (rpy) {
                decodificar(carga, rpy);
            }
            if (inicio) {
                *inicio = i;
            }
            if (faltan) {
                *faltan = 0;
            }
            return TM151_OK;
        }
        if (primero == TM151_SIN_CABECERA) {
            primero = r;
            inicio_primero = i;
        }
        i += total; /* como EasyProtocol: la trama entera se descarta */
    }
    if (primero != TM151_SIN_CABECERA) {
        if (inicio) {
            *inicio = inicio_primero;
        }
        if (faltan) {
            *faltan = 0;
        }
        return primero;
    }
    /* Sin cabecera. Si el ultimo byte es AA, puede ser el principio de una. */
    bool aa_final = (n > 0 && buf[n - 1] == TM151_CABECERA_1);
    if (inicio) {
        *inicio = aa_final ? n - 1 : n;
    }
    if (faltan) {
        *faltan = aa_final ? 1 : 0;
    }
    return TM151_SIN_CABECERA;
}

const char *tm151_resultado_texto(tm151_resultado_t r)
{
    switch (r) {
    case TM151_OK:
        return "ok";
    case TM151_INCOMPLETA:
        return "trama incompleta";
    case TM151_SIN_CABECERA:
        return "sin cabecera AA 55";
    case TM151_CRC_MALO:
        return "CRC malo";
    case TM151_OTRA_TRAMA:
        return "otra trama";
    }
    return "?";
}
