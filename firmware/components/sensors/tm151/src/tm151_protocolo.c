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

size_t tm151_armar_pedido(uint8_t buf[TM151_LARGO_PEDIDO], uint8_t cmd)
{
    /* Encabezado de Ep_Request: cmd = pedido, qos = 0, del host al broadcast. */
    const uint32_t encabezado = TM151_CMD_PEDIDO | (TM151_ID_HOST << 10) | (TM151_ID_BROADCAST << 21);
    buf[0] = TM151_CABECERA_1;
    buf[1] = TM151_CABECERA_2;
    buf[2] = 8; /* sizeof(Ep_Request) */
    escribir_le32(&buf[3], encabezado);
    buf[7] = (uint8_t)(cmd & 0x7Fu); /* cmdRequest */
    buf[8] = 0;                      /* reserved[3] */
    buf[9] = 0;
    buf[10] = 0;
    uint16_t crc = tm151_crc16(&buf[2], 9); /* largo + carga */
    buf[11] = (uint8_t)crc;
    buf[12] = (uint8_t)(crc >> 8);
    return TM151_LARGO_PEDIDO;
}

size_t tm151_armar_pedido_rpy(uint8_t buf[TM151_LARGO_PEDIDO])
{
    return tm151_armar_pedido(buf, TM151_CMD_RPY);
}

void tm151_lector_iniciar(tm151_lector_t *l)
{
    memset(l, 0, sizeof(*l));
}

/* Quita los k primeros bytes guardados. */
static void lector_descartar(tm151_lector_t *l, uint8_t k)
{
    memmove(l->buf, l->buf + k, (size_t)(l->n - k));
    l->n = (uint8_t)(l->n - k);
    l->descartados += k;
}

bool tm151_lector_byte(tm151_lector_t *l, uint8_t b, tm151_trama_t *t)
{
    if (l->n >= sizeof(l->buf)) { /* no pasa: una trama completa se resuelve antes */
        lector_descartar(l, 1);
    }
    l->buf[l->n++] = b;
    while (l->n > 0) {
        if (l->buf[0] != TM151_CABECERA_1) {
            lector_descartar(l, 1);
            continue;
        }
        if (l->n < 2) {
            return false;
        }
        if (l->buf[1] != TM151_CABECERA_2) {
            lector_descartar(l, 1);
            continue;
        }
        if (l->n < 3) {
            return false;
        }
        const uint8_t largo = l->buf[2];
        if (largo == 0 || largo > TM151_CARGA_MAX) {
            lector_descartar(l, 1); /* no era una cabecera */
            continue;
        }
        const size_t total = 3u + largo + 2u;
        if (l->n < total) {
            return false;
        }
        const uint16_t recibido = (uint16_t)(l->buf[3 + largo] | (l->buf[4 + largo] << 8));
        if (tm151_crc16(&l->buf[2], (size_t)largo + 1u) != recibido) {
            l->crc_malo++;
            lector_descartar(l, 1); /* puede empezar otra trama dentro de esta */
            continue;
        }
        const uint32_t encabezado = leer_le32(&l->buf[3]);
        t->cmd = (uint8_t)(encabezado & 0x7Fu);
        t->de_id = (uint16_t)((encabezado >> 10) & 0x7FFu);
        t->carga = &l->buf[3];
        t->largo = largo;
        l->tramas++;
        l->n = 0; /* la trama sigue en buf hasta el proximo byte */
        return true;
    }
    return false;
}

bool tm151_leer_crudo(const tm151_trama_t *t, tm151_crudo_t *c)
{
    if (t->cmd != TM151_CMD_CRUDO || t->largo != TM151_CARGA_CRUDO) {
        return false;
    }
    const uint8_t *p = t->carga;
    c->marca_us = leer_le32(p + 4);
    for (int i = 0; i < 3; i++) {
        c->giro_rad_s[i] = leer_float_le(p + 8 + 4 * i);
        c->acel_g[i] = leer_float_le(p + 20 + 4 * i);
        c->mag[i] = leer_float_le(p + 32 + 4 * i);
    }
    return true;
}

bool tm151_leer_estado(const tm151_trama_t *t, tm151_estado_t *e)
{
    if (t->cmd != TM151_CMD_ESTADO || t->largo != TM151_CARGA_ESTADO) {
        return false;
    }
    const uint8_t *p = t->carga;
    e->marca_us = leer_le32(p + 4);
    e->temperatura_c = leer_float_le(p + 8);
    e->frecuencia_hz = (uint16_t)(p[12] | (p[13] << 8));
    e->estado = (uint16_t)(p[14] | (p[15] << 8));
    return true;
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
