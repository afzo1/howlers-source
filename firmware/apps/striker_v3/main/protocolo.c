/*
 * Striker v3 - protocolo UDP/JSON con la PC.
 *
 * Lector de JSON minimo, sin memoria dinamica: recorre el datagrama una vez,
 * guarda solo los campos que conoce ("t", "m" y "seq") y salta los demas,
 * aunque traigan listas u objetos (por ejemplo, "pts" de una ruta). Cualquier
 * cosa que no sea un objeto JSON completo se rechaza.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "protocolo.h"

#define PROFUNDIDAD_MAX 8 /* listas u objetos anidados dentro de un campo */

typedef struct {
    const char *p;
    const char *fin;
} lector_t;

static bool es_digito(char c)
{
    return c >= '0' && c <= '9';
}

static bool es_hex(char c)
{
    return es_digito(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

static void saltar_espacios(lector_t *l)
{
    while (l->p < l->fin && (*l->p == ' ' || *l->p == '\t' || *l->p == '\n' || *l->p == '\r')) {
        l->p++;
    }
}

/* Lee una cadena JSON. Si dst no es NULL copia hasta cap-1 bytes y marca
 * *larga si no cupo. Devuelve false si la cadena no es valida. */
static bool leer_cadena(lector_t *l, char *dst, size_t cap, bool *larga)
{
    size_t n = 0;
    bool no_cupo = false;
    if (l->p >= l->fin || *l->p != '"') {
        return false;
    }
    l->p++;
    while (l->p < l->fin) {
        unsigned char c = (unsigned char)*l->p++;
        if (c == '"') {
            if (dst != NULL && cap > 0) {
                dst[n] = '\0';
            }
            if (larga != NULL) {
                *larga = no_cupo;
            }
            return true;
        }
        if (c < 0x20) {
            return false; /* JSON no admite caracteres de control sin escapar */
        }
        if (c == '\\') {
            if (l->p >= l->fin) {
                return false;
            }
            char e = *l->p++;
            switch (e) {
            case '"':
            case '\\':
            case '/':
                c = (unsigned char)e;
                break;
            case 'b':
                c = '\b';
                break;
            case 'f':
                c = '\f';
                break;
            case 'n':
                c = '\n';
                break;
            case 'r':
                c = '\r';
                break;
            case 't':
                c = '\t';
                break;
            case 'u':
                for (int i = 0; i < 4; i++) {
                    if (l->p >= l->fin || !es_hex(*l->p)) {
                        return false;
                    }
                    l->p++;
                }
                c = '?'; /* los textos que interesan son ASCII simple */
                break;
            default:
                return false;
            }
        }
        if (dst != NULL) {
            if (n + 1 < cap) {
                dst[n++] = (char)c;
            } else {
                no_cupo = true;
            }
        }
    }
    return false; /* la cadena no se cerro */
}

/* Lee un numero JSON. *entero queda en true si es un entero sin signo que
 * cabe en 32 bits (sin fraccion ni exponente), con su valor en *valor. */
static bool leer_numero(lector_t *l, bool *entero, uint32_t *valor)
{
    bool negativo = false;
    bool fraccion = false;
    bool desborde = false;
    uint64_t v = 0;

    if (l->p < l->fin && *l->p == '-') {
        negativo = true;
        l->p++;
    }
    if (l->p >= l->fin) {
        return false;
    }
    if (*l->p == '0') {
        l->p++;
    } else if (*l->p >= '1' && *l->p <= '9') {
        while (l->p < l->fin && es_digito(*l->p)) {
            if (!desborde) {
                v = v * 10u + (uint64_t)(*l->p - '0');
                if (v > UINT32_MAX) {
                    desborde = true;
                }
            }
            l->p++;
        }
    } else {
        return false;
    }
    if (l->p < l->fin && *l->p == '.') {
        l->p++;
        fraccion = true;
        if (l->p >= l->fin || !es_digito(*l->p)) {
            return false;
        }
        while (l->p < l->fin && es_digito(*l->p)) {
            l->p++;
        }
    }
    if (l->p < l->fin && (*l->p == 'e' || *l->p == 'E')) {
        l->p++;
        fraccion = true;
        if (l->p < l->fin && (*l->p == '+' || *l->p == '-')) {
            l->p++;
        }
        if (l->p >= l->fin || !es_digito(*l->p)) {
            return false;
        }
        while (l->p < l->fin && es_digito(*l->p)) {
            l->p++;
        }
    }
    *entero = !negativo && !fraccion && !desborde;
    *valor = (uint32_t)v;
    return true;
}

static bool leer_literal(lector_t *l, const char *palabra)
{
    size_t n = strlen(palabra);
    if ((size_t)(l->fin - l->p) < n || memcmp(l->p, palabra, n) != 0) {
        return false;
    }
    l->p += n;
    return true;
}

/* Salta un valor cualquiera (cadena, numero, literal, lista u objeto). */
static bool saltar_valor(lector_t *l, int profundidad)
{
    if (profundidad > PROFUNDIDAD_MAX) {
        return false;
    }
    saltar_espacios(l);
    if (l->p >= l->fin) {
        return false;
    }
    char c = *l->p;
    if (c == '"') {
        return leer_cadena(l, NULL, 0, NULL);
    }
    if (c == '{' || c == '[') {
        char cierre = (c == '{') ? '}' : ']';
        l->p++;
        saltar_espacios(l);
        if (l->p < l->fin && *l->p == cierre) {
            l->p++;
            return true;
        }
        for (;;) {
            if (c == '{') {
                saltar_espacios(l);
                if (!leer_cadena(l, NULL, 0, NULL)) {
                    return false;
                }
                saltar_espacios(l);
                if (l->p >= l->fin || *l->p != ':') {
                    return false;
                }
                l->p++;
            }
            if (!saltar_valor(l, profundidad + 1)) {
                return false;
            }
            saltar_espacios(l);
            if (l->p >= l->fin) {
                return false;
            }
            if (*l->p == ',') {
                l->p++;
                continue;
            }
            if (*l->p == cierre) {
                l->p++;
                return true;
            }
            return false;
        }
    }
    if (c == 't') {
        return leer_literal(l, "true");
    }
    if (c == 'f') {
        return leer_literal(l, "false");
    }
    if (c == 'n') {
        return leer_literal(l, "null");
    }
    bool entero = false;
    uint32_t valor = 0;
    return leer_numero(l, &entero, &valor);
}

static const struct {
    const char *nombre;
    tipo_msg_t tipo;
} TIPOS[] = {
    {"hb", MSG_LATIDO},       {"modo", MSG_MODO}, {"parar", MSG_PARAR},       {"rearmar", MSG_REARMAR},
    {"vel", MSG_VEL},         {"ruta", MSG_RUTA}, {"autotune", MSG_AUTOTUNE},
};

static const char *const MODOS_PEDIBLES[] = {"idle", "teleop", "ruta", "autotune", "calibracion"};

/* Lee el valor de un campo de texto conocido ("t" o "m"). */
static bool leer_campo_texto(lector_t *l, char *dst, size_t cap, bool *visto, bool *largo, bool *mal)
{
    if (*visto) {
        *mal = true; /* campo repetido */
    }
    if (*l->p != '"') {
        *mal = true; /* no es una cadena */
        return saltar_valor(l, 0);
    }
    *visto = true;
    return leer_cadena(l, dst, cap, largo);
}

proto_err_t proto_parsear(const char *datos, size_t largo, mensaje_t *m)
{
    memset(m, 0, sizeof(*m));
    if (datos == NULL || largo == 0 || largo > PROTO_MAX_DATAGRAMA) {
        return PROTO_ERR_LARGO;
    }

    lector_t l = {datos, datos + largo};
    char tipo[PROTO_MAX_TEXTO] = "";
    bool hay_tipo = false, tipo_largo = false;
    bool hay_modo = false, modo_largo = false;
    bool campo_mal = false;

    saltar_espacios(&l);
    if (l.p >= l.fin || *l.p != '{') {
        return PROTO_ERR_JSON;
    }
    l.p++;
    saltar_espacios(&l);
    if (l.p < l.fin && *l.p == '}') {
        l.p++;
    } else {
        for (;;) {
            char clave[PROTO_MAX_TEXTO];
            bool clave_larga = false;
            saltar_espacios(&l);
            if (!leer_cadena(&l, clave, sizeof(clave), &clave_larga)) {
                return PROTO_ERR_JSON;
            }
            saltar_espacios(&l);
            if (l.p >= l.fin || *l.p != ':') {
                return PROTO_ERR_JSON;
            }
            l.p++;
            saltar_espacios(&l);
            if (l.p >= l.fin) {
                return PROTO_ERR_JSON;
            }

            bool ok;
            if (!clave_larga && strcmp(clave, "t") == 0) {
                ok = leer_campo_texto(&l, tipo, sizeof(tipo), &hay_tipo, &tipo_largo, &campo_mal);
            } else if (!clave_larga && strcmp(clave, "m") == 0) {
                ok = leer_campo_texto(&l, m->modo, sizeof(m->modo), &hay_modo, &modo_largo, &campo_mal);
            } else if (!clave_larga && strcmp(clave, "seq") == 0) {
                if (m->con_seq) {
                    campo_mal = true; /* repetido */
                }
                if (*l.p == '-' || es_digito(*l.p)) {
                    bool entero = false;
                    uint32_t v = 0;
                    ok = leer_numero(&l, &entero, &v);
                    if (ok && entero) {
                        m->con_seq = true;
                        m->seq = v;
                    } else {
                        campo_mal = true; /* negativo, con decimales o mayor que 2^32 - 1 */
                    }
                } else {
                    campo_mal = true;
                    ok = saltar_valor(&l, 0);
                }
            } else {
                ok = saltar_valor(&l, 0); /* campo que este paquete no usa */
            }
            if (!ok) {
                return PROTO_ERR_JSON;
            }

            saltar_espacios(&l);
            if (l.p >= l.fin) {
                return PROTO_ERR_JSON;
            }
            if (*l.p == ',') {
                l.p++;
                continue;
            }
            if (*l.p == '}') {
                l.p++;
                break;
            }
            return PROTO_ERR_JSON;
        }
    }
    /* Despues del objeto solo se aceptan espacios o ceros de relleno. */
    while (l.p < l.fin && (*l.p == ' ' || *l.p == '\t' || *l.p == '\n' || *l.p == '\r' || *l.p == '\0')) {
        l.p++;
    }
    if (l.p != l.fin) {
        return PROTO_ERR_JSON;
    }

    if (!hay_tipo) {
        return campo_mal ? PROTO_ERR_CAMPO : PROTO_ERR_SIN_TIPO;
    }
    m->tipo = MSG_DESCONOCIDO;
    if (!tipo_largo) {
        for (size_t i = 0; i < sizeof(TIPOS) / sizeof(TIPOS[0]); i++) {
            if (strcmp(tipo, TIPOS[i].nombre) == 0) {
                m->tipo = TIPOS[i].tipo;
            }
        }
    }
    if (m->tipo == MSG_DESCONOCIDO) {
        return PROTO_ERR_TIPO;
    }
    if (campo_mal) {
        return PROTO_ERR_CAMPO;
    }
    if (m->tipo == MSG_MODO) {
        bool valido = false;
        if (hay_modo && !modo_largo) {
            for (size_t i = 0; i < sizeof(MODOS_PEDIBLES) / sizeof(MODOS_PEDIBLES[0]); i++) {
                if (strcmp(m->modo, MODOS_PEDIBLES[i]) == 0) {
                    valido = true;
                }
            }
        }
        if (!valido) {
            return PROTO_ERR_CAMPO;
        }
    }
    return PROTO_OK;
}

const char *proto_error_texto(proto_err_t e)
{
    switch (e) {
    case PROTO_OK:
        return "";
    case PROTO_ERR_LARGO:
        return "datagrama vacio o de mas de 512 B";
    case PROTO_ERR_JSON:
        return "no es un objeto JSON valido";
    case PROTO_ERR_SIN_TIPO:
        return "falta el campo t";
    case PROTO_ERR_TIPO:
        return "tipo desconocido";
    case PROTO_ERR_CAMPO:
        return "campo faltante, repetido o fuera de rango";
    }
    return "error";
}

/* Copia un texto quitando lo que romperia el JSON (comillas, barras y
 * caracteres de control). Los textos del firmware ya son ASCII simple. */
static void copiar_limpio(char *dst, size_t cap, const char *src)
{
    size_t n = 0;
    if (cap == 0) {
        return;
    }
    for (; src != NULL && *src != '\0' && n + 1 < cap; src++) {
        char c = *src;
        dst[n++] = (c == '"' || c == '\\' || (unsigned char)c < 0x20) ? '?' : c;
    }
    dst[n] = '\0';
}

int proto_ack(char *out, size_t cap, bool con_seq, uint32_t seq, bool ok, const char *err)
{
    char limpio[64];
    copiar_limpio(limpio, sizeof(limpio), err);
    if (con_seq) {
        return snprintf(out, cap, "{\"t\":\"ack\",\"seq\":%lu,\"ok\":%s,\"err\":\"%s\"}", (unsigned long)seq,
                        ok ? "true" : "false", limpio);
    }
    return snprintf(out, cap, "{\"t\":\"ack\",\"ok\":%s,\"err\":\"%s\"}", ok ? "true" : "false", limpio);
}

int proto_tel(char *out, size_t cap, uint32_t ms, const char *modo, const char *falla, const float pose[6])
{
    char m[PROTO_MAX_TEXTO];
    char f[32];
    double v[6];
    copiar_limpio(m, sizeof(m), modo);
    copiar_limpio(f, sizeof(f), falla);
    for (int i = 0; i < 6; i++) {
        v[i] = isfinite(pose[i]) ? (double)pose[i] : 0.0; /* "nan" no es JSON */
    }
    return snprintf(out, cap,
                    "{\"t\":\"tel\",\"ms\":%lu,\"modo\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"th\":%.3f,"
                    "\"xr\":%.3f,\"yr\":%.3f,\"thr\":%.3f,\"falla\":\"%s\"}",
                    (unsigned long)ms, m, v[0], v[1], v[2], v[3], v[4], v[5], f);
}
