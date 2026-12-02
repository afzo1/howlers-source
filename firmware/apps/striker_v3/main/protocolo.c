/*
 * Striker v3 - protocolo UDP/JSON con la PC.
 *
 * Lector de JSON minimo, sin memoria dinamica: recorre el datagrama una vez,
 * guarda los campos que conoce (tabla CAMPOS) y salta los demas, aunque
 * traigan listas u objetos. Cualquier cosa que no sea un objeto JSON completo
 * se rechaza. Al final revisa solo los campos del tipo del mensaje (P6a: vel,
 * ruta y autotune): faltantes, repetidos, de otra clase o fuera de rango.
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
 * cabe en 32 bits (sin fraccion ni exponente), con su valor en *valor; *real
 * recibe su valor (18 cifras significativas como mucho; +-inf si se desborda). */
static bool leer_numero(lector_t *l, bool *entero, uint32_t *valor, double *real)
{
    bool negativo = false;
    bool fraccion = false;
    bool desborde = false;
    uint64_t v = 0;
    uint64_t mant = 0; /* cifras significativas */
    int cifras = 0;
    long exp10 = 0;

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
            const unsigned d = (unsigned)(*l->p - '0');
            if (!desborde) {
                v = v * 10u + d;
                if (v > UINT32_MAX) {
                    desborde = true;
                }
            }
            if (cifras < 18) {
                mant = mant * 10u + d;
                cifras++;
            } else {
                exp10++;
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
            if (cifras < 18) {
                mant = mant * 10u + (uint64_t)(*l->p - '0');
                if (mant != 0) {
                    cifras++; /* los ceros de adelante no cuentan */
                }
                exp10--;
            }
            l->p++;
        }
    }
    if (l->p < l->fin && (*l->p == 'e' || *l->p == 'E')) {
        long e = 0;
        bool e_neg = false;
        l->p++;
        fraccion = true;
        if (l->p < l->fin && (*l->p == '+' || *l->p == '-')) {
            e_neg = (*l->p == '-');
            l->p++;
        }
        if (l->p >= l->fin || !es_digito(*l->p)) {
            return false;
        }
        while (l->p < l->fin && es_digito(*l->p)) {
            if (e < 100000) {
                e = e * 10 + (*l->p - '0');
            }
            l->p++;
        }
        exp10 += e_neg ? -e : e;
    }
    double r = (double)mant;
    if (mant != 0) {
        /* Sin pow(): a lo sumo 400 pasos, y solo con exponentes raros. */
        for (long i = 0; i < exp10 && i < 400 && isfinite(r); i++) {
            r *= 10.0;
        }
        for (long i = 0; i > exp10 && i > -400 && r != 0.0; i--) {
            r /= 10.0;
        }
    }
    *real = negativo ? -r : r;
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
    double real = 0.0;
    return leer_numero(l, &entero, &valor, &real);
}

static const struct {
    const char *nombre;
    tipo_msg_t tipo;
} TIPOS[] = {
    {"hb", MSG_LATIDO},       {"modo", MSG_MODO}, {"parar", MSG_PARAR},       {"rearmar", MSG_REARMAR},
    {"vel", MSG_VEL},         {"ruta", MSG_RUTA}, {"autotune", MSG_AUTOTUNE},
};

static const char *const MODOS_PEDIBLES[] = {"idle", "teleop", "ruta", "autotune", "calibracion"};

/* Campos conocidos. Los demas se saltan (asi una PC mas nueva no rompe nada). */
typedef enum {
    C_T = 0,
    C_M,
    C_SEQ,
    C_VX,
    C_VY,
    C_W,
    C_LIM,
    C_TIPO,
    C_L,
    C_RUMBO,
    C_V,
    C_R,
    C_HORARIO,
    C_VUELTAS,
    C_PTS,
    C_IP,
    C_PUERTO,
    C_ESCALA,
    C_SOLO_DATOS,
    C_N
} campo_id_t;

typedef enum { K_TEXTO, K_NUMERO, K_BOOL, K_PUNTOS } clase_t;

static const struct {
    const char *nombre;
    clase_t clase;
} CAMPOS[C_N] = {
    [C_T] = {"t", K_TEXTO},          [C_M] = {"m", K_TEXTO},           [C_SEQ] = {"seq", K_NUMERO},
    [C_VX] = {"vx", K_NUMERO},       [C_VY] = {"vy", K_NUMERO},        [C_W] = {"w", K_NUMERO},
    [C_LIM] = {"lim", K_NUMERO},     [C_TIPO] = {"tipo", K_TEXTO},     [C_L] = {"L", K_NUMERO},
    [C_RUMBO] = {"rumbo", K_NUMERO}, [C_V] = {"v", K_NUMERO},          [C_R] = {"R", K_NUMERO},
    [C_HORARIO] = {"horario", K_BOOL}, [C_VUELTAS] = {"vueltas", K_NUMERO}, [C_PTS] = {"pts", K_PUNTOS},
    [C_IP] = {"ip", K_TEXTO},        [C_PUERTO] = {"puerto", K_NUMERO}, [C_ESCALA] = {"escala", K_NUMERO},
    [C_SOLO_DATOS] = {"solo_datos", K_BOOL},
};

#define B(c) (1u << (c))

/* Campos que cuentan para cada tipo: un campo de otro tipo se ignora. */
static uint32_t campos_del_tipo(tipo_msg_t t)
{
    const uint32_t comunes = B(C_T) | B(C_SEQ);
    switch (t) {
    case MSG_MODO:
        return comunes | B(C_M);
    case MSG_VEL:
        return comunes | B(C_VX) | B(C_VY) | B(C_W) | B(C_LIM);
    case MSG_RUTA:
        return comunes | B(C_TIPO) | B(C_L) | B(C_RUMBO) | B(C_V) | B(C_R) | B(C_HORARIO) | B(C_VUELTAS) |
               B(C_PTS) | B(C_LIM);
    case MSG_AUTOTUNE:
        return comunes | B(C_IP) | B(C_PUERTO) | B(C_ESCALA) | B(C_LIM) | B(C_SOLO_DATOS);
    default:
        return comunes;
    }
}

typedef struct {
    uint32_t vistos; /* campos leidos */
    uint32_t malos;  /* campos repetidos o de una clase o valor que no sirve */
    char tipo[PROTO_MAX_TEXTO];
    char tipo_ruta[PROTO_MAX_TEXTO];
    char ip[PROTO_MAX_TEXTO];
    uint32_t largos; /* textos que no cupieron */
    double num[C_N];
    bool sino[C_N];
} lectura_t;

static int buscar_campo(const char *clave)
{
    for (int i = 0; i < C_N; i++) {
        if (strcmp(clave, CAMPOS[i].nombre) == 0) {
            return i;
        }
    }
    return -1;
}

static char *destino_texto(lectura_t *e, mensaje_t *m, int id, size_t *cap)
{
    switch (id) {
    case C_T:
        *cap = sizeof(e->tipo);
        return e->tipo;
    case C_M:
        *cap = sizeof(m->modo);
        return m->modo;
    case C_TIPO:
        *cap = sizeof(e->tipo_ruta);
        return e->tipo_ruta;
    default:
        *cap = sizeof(e->ip);
        return e->ip;
    }
}

/* "pts": [[x, y, theta, t], ...]. Marca *mal si un punto no tiene 4 numeros
 * finitos o si hay mas de PROTO_MAX_PUNTOS; devuelve false si no es JSON. */
static bool leer_puntos(lector_t *l, mensaje_t *m, bool *mal)
{
    int n = 0;
    if (*l->p != '[') {
        *mal = true;
        return saltar_valor(l, 0);
    }
    l->p++;
    saltar_espacios(l);
    if (l->p < l->fin && *l->p == ']') {
        l->p++;
        m->num_puntos = 0;
        return true;
    }
    for (;;) {
        saltar_espacios(l);
        if (l->p >= l->fin) {
            return false;
        }
        int k = 0;
        if (*l->p != '[') {
            *mal = true;
            if (!saltar_valor(l, 1)) {
                return false;
            }
        } else {
            l->p++;
            saltar_espacios(l);
            if (l->p < l->fin && *l->p == ']') {
                l->p++; /* punto vacio */
            } else {
                for (;;) {
                    saltar_espacios(l);
                    if (l->p >= l->fin) {
                        return false;
                    }
                    if (*l->p == '-' || es_digito(*l->p)) {
                        bool entero = false;
                        uint32_t u = 0;
                        double d = 0.0;
                        if (!leer_numero(l, &entero, &u, &d)) {
                            return false;
                        }
                        if (!(fabs(d) < 1e6)) {
                            *mal = true;
                        } else if (k < 4 && n < PROTO_MAX_PUNTOS) {
                            m->puntos[n][k] = (float)d;
                        }
                    } else {
                        *mal = true;
                        if (!saltar_valor(l, 2)) {
                            return false;
                        }
                    }
                    k++;
                    saltar_espacios(l);
                    if (l->p >= l->fin) {
                        return false;
                    }
                    if (*l->p == ',') {
                        l->p++;
                        continue;
                    }
                    if (*l->p == ']') {
                        l->p++;
                        break;
                    }
                    return false;
                }
            }
        }
        if (k != 4) {
            *mal = true;
        }
        n++;
        saltar_espacios(l);
        if (l->p >= l->fin) {
            return false;
        }
        if (*l->p == ',') {
            l->p++;
            continue;
        }
        if (*l->p == ']') {
            l->p++;
            break;
        }
        return false;
    }
    if (n > PROTO_MAX_PUNTOS) {
        *mal = true;
    }
    m->num_puntos = (n > PROTO_MAX_PUNTOS) ? PROTO_MAX_PUNTOS : n;
    return true;
}

/* Lee el valor del campo id. Devuelve false solo si no es JSON valido. */
static bool leer_valor(lector_t *l, lectura_t *e, mensaje_t *m, int id)
{
    bool mal = (e->vistos & B(id)) != 0; /* repetido */
    bool ok = true;
    e->vistos |= B(id);
    switch (CAMPOS[id].clase) {
    case K_TEXTO: {
        if (*l->p != '"') {
            mal = true;
            ok = saltar_valor(l, 0);
            break;
        }
        size_t cap = 0;
        char *dst = destino_texto(e, m, id, &cap);
        bool largo = false;
        ok = leer_cadena(l, dst, cap, &largo);
        if (largo) {
            e->largos |= B(id);
        }
        break;
    }
    case K_NUMERO: {
        if (*l->p != '-' && !es_digito(*l->p)) {
            mal = true;
            ok = saltar_valor(l, 0);
            break;
        }
        bool entero = false;
        uint32_t u = 0;
        double d = 0.0;
        ok = leer_numero(l, &entero, &u, &d);
        if (!ok) {
            break;
        }
        if (id == C_SEQ) {
            if (entero) {
                m->con_seq = true;
                m->seq = u;
            } else {
                mal = true; /* negativo, con decimales o mayor que 2^32 - 1 */
            }
        } else if (!(fabs(d) < 1e9)) {
            mal = true; /* infinito o absurdo */
        } else {
            e->num[id] = d;
        }
        break;
    }
    case K_BOOL:
        if (*l->p == 't' && leer_literal(l, "true")) {
            e->sino[id] = true;
        } else if (*l->p == 'f' && leer_literal(l, "false")) {
            e->sino[id] = false;
        } else {
            mal = true;
            ok = saltar_valor(l, 0);
        }
        break;
    case K_PUNTOS:
        ok = leer_puntos(l, m, &mal);
        break;
    }
    if (mal) {
        e->malos |= B(id);
    }
    return ok;
}

/* Un entero en [min, max] (sin decimales). */
static bool entero_en(double d, long min, long max, long *out)
{
    if (!(d >= (double)min && d <= (double)max) || (double)(long)d != d) {
        return false;
    }
    *out = (long)d;
    return true;
}

/* "192.168.1.10" -> IP en el orden de la red (192 en el byte bajo). */
static bool leer_ip(const char *s, uint32_t *ip)
{
    uint32_t r = 0;
    for (int i = 0; i < 4; i++) {
        unsigned v = 0;
        int cifras = 0;
        while (es_digito(*s) && cifras < 3) {
            v = v * 10u + (unsigned)(*s - '0');
            s++;
            cifras++;
        }
        if (cifras == 0 || v > 255 || es_digito(*s)) {
            return false;
        }
        r |= (uint32_t)v << (8 * i);
        if (i < 3) {
            if (*s != '.') {
                return false;
            }
            s++;
        }
    }
    if (*s != '\0' || r == 0) {
        return false;
    }
    *ip = r;
    return true;
}

static void marcar(mensaje_t *m, int id)
{
    if (m->campo[0] == '\0') {
        snprintf(m->campo, sizeof(m->campo), "%s", CAMPOS[id].nombre);
    }
}

/* Revisa los campos del tipo ya conocido y llena m. false: m->campo dice cual. */
static bool validar(const lectura_t *e, mensaje_t *m)
{
    const uint32_t tiene = e->vistos;
    long n = 0;
    /* El limite de potencia: 1..100 en vel y ruta; 0..100 en autotune (0 = el de siempre). */
    m->lim = (m->tipo == MSG_AUTOTUNE) ? 0 : PROTO_LIM_DEFECTO;
    if (tiene & B(C_LIM)) {
        if (!entero_en(e->num[C_LIM], (m->tipo == MSG_AUTOTUNE) ? 0 : 1, 100, &n)) {
            marcar(m, C_LIM);
            return false;
        }
        m->lim = (int)n;
    }
    switch (m->tipo) {
    case MSG_MODO: {
        bool valido = false;
        if ((tiene & B(C_M)) && !(e->largos & B(C_M))) {
            for (size_t i = 0; i < sizeof(MODOS_PEDIBLES) / sizeof(MODOS_PEDIBLES[0]); i++) {
                if (strcmp(m->modo, MODOS_PEDIBLES[i]) == 0) {
                    valido = true;
                }
            }
        }
        if (!valido) {
            marcar(m, C_M);
        }
        return valido;
    }
    case MSG_VEL: {
        static const int req[] = {C_VX, C_VY, C_W};
        for (size_t i = 0; i < 3; i++) {
            if (!(tiene & B(req[i])) || !(fabs(e->num[req[i]]) <= 10.0)) {
                marcar(m, req[i]);
                return false;
            }
        }
        m->vx = (float)e->num[C_VX];
        m->vy = (float)e->num[C_VY];
        m->w = (float)e->num[C_W];
        return true;
    }
    case MSG_RUTA: {
        static const char *const NOMBRES[] = {"", "recta", "circulo", "ocho", "wp"};
        m->ruta = PROTO_RUTA_NINGUNA;
        if ((tiene & B(C_TIPO)) && !(e->largos & B(C_TIPO))) {
            for (int i = 1; i <= PROTO_RUTA_PUNTOS; i++) {
                if (strcmp(e->tipo_ruta, NOMBRES[i]) == 0) {
                    m->ruta = (proto_ruta_t)i;
                }
            }
        }
        if (m->ruta == PROTO_RUTA_NINGUNA) {
            marcar(m, C_TIPO);
            return false;
        }
        if (m->ruta == PROTO_RUTA_PUNTOS) {
            if (!(tiene & B(C_PTS)) || m->num_puntos < 2) {
                marcar(m, C_PTS);
                return false;
            }
            return true;
        }
        /* recta, circulo y ocho: velocidad y largo o radio, positivos */
        const int medida = (m->ruta == PROTO_RUTA_RECTA) ? C_L : C_R;
        if (!(tiene & B(medida)) || !(e->num[medida] > 0.0 && e->num[medida] <= 100.0)) {
            marcar(m, medida);
            return false;
        }
        if (!(tiene & B(C_V)) || !(e->num[C_V] > 0.0 && e->num[C_V] <= 10.0)) {
            marcar(m, C_V);
            return false;
        }
        m->v_m_s = (float)e->num[C_V];
        if (m->ruta == PROTO_RUTA_RECTA) {
            m->largo_m = (float)e->num[C_L];
            if ((tiene & B(C_RUMBO)) && !(fabs(e->num[C_RUMBO]) <= 7.0)) {
                marcar(m, C_RUMBO);
                return false;
            }
            m->rumbo_rad = (tiene & B(C_RUMBO)) ? (float)e->num[C_RUMBO] : 0.0f;
            return true;
        }
        m->radio_m = (float)e->num[C_R];
        m->horario = (m->ruta == PROTO_RUTA_CIRCULO) && (tiene & B(C_HORARIO)) && e->sino[C_HORARIO];
        m->vueltas = 1;
        if (tiene & B(C_VUELTAS)) {
            if (!entero_en(e->num[C_VUELTAS], 1, 255, &n)) {
                marcar(m, C_VUELTAS);
                return false;
            }
            m->vueltas = (int)n;
        }
        return true;
    }
    case MSG_AUTOTUNE:
        if (!(tiene & B(C_IP)) || (e->largos & B(C_IP)) || !leer_ip(e->ip, &m->ip)) {
            marcar(m, C_IP);
            return false;
        }
        m->puerto = 0;
        if (tiene & B(C_PUERTO)) {
            if (!entero_en(e->num[C_PUERTO], 1, 65535, &n)) {
                marcar(m, C_PUERTO);
                return false;
            }
            m->puerto = (uint16_t)n;
        }
        m->escala = 1.0f;
        if (tiene & B(C_ESCALA)) {
            if (!(e->num[C_ESCALA] > 0.0 && e->num[C_ESCALA] <= 10.0)) {
                marcar(m, C_ESCALA);
                return false;
            }
            m->escala = (float)e->num[C_ESCALA];
        }
        m->solo_datos = (tiene & B(C_SOLO_DATOS)) && e->sino[C_SOLO_DATOS];
        return true;
    default:
        return true;
    }
}

proto_err_t proto_parsear(const char *datos, size_t largo, mensaje_t *m)
{
    memset(m, 0, sizeof(*m));
    if (datos == NULL || largo == 0 || largo > PROTO_MAX_DATAGRAMA) {
        return PROTO_ERR_LARGO;
    }

    lector_t l = {datos, datos + largo};
    lectura_t e;
    memset(&e, 0, sizeof(e));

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

            const int id = clave_larga ? -1 : buscar_campo(clave);
            const bool ok = (id >= 0) ? leer_valor(&l, &e, m, id) : saltar_valor(&l, 0);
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

    if (!(e.vistos & B(C_T)) || (e.malos & B(C_T))) {
        if (e.malos & (B(C_T) | B(C_SEQ))) {
            marcar(m, (e.malos & B(C_T)) ? C_T : C_SEQ);
            return PROTO_ERR_CAMPO;
        }
        return PROTO_ERR_SIN_TIPO;
    }
    m->tipo = MSG_DESCONOCIDO;
    if (!(e.largos & B(C_T))) {
        for (size_t i = 0; i < sizeof(TIPOS) / sizeof(TIPOS[0]); i++) {
            if (strcmp(e.tipo, TIPOS[i].nombre) == 0) {
                m->tipo = TIPOS[i].tipo;
            }
        }
    }
    if (m->tipo == MSG_DESCONOCIDO) {
        return PROTO_ERR_TIPO;
    }
    const uint32_t malos = e.malos & campos_del_tipo(m->tipo);
    if (malos != 0) {
        for (int i = 0; i < C_N; i++) {
            if (malos & B(i)) {
                marcar(m, i);
                break;
            }
        }
        return PROTO_ERR_CAMPO;
    }
    if (!validar(&e, m)) {
        return PROTO_ERR_CAMPO;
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

int proto_tel(char *out, size_t cap, uint32_t ms, const char *modo, const char *falla, const char *fin,
              const float pose[8])
{
    char m[PROTO_MAX_TEXTO];
    char f[32];
    char r[PROTO_MAX_TEXTO];
    double v[8];
    copiar_limpio(m, sizeof(m), modo);
    copiar_limpio(f, sizeof(f), falla);
    copiar_limpio(r, sizeof(r), fin);
    for (int i = 0; i < 8; i++) {
        v[i] = isfinite(pose[i]) ? (double)pose[i] : 0.0; /* "nan" no es JSON */
    }
    return snprintf(out, cap,
                    "{\"t\":\"tel\",\"ms\":%lu,\"modo\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"th\":%.3f,"
                    "\"xr\":%.3f,\"yr\":%.3f,\"thr\":%.3f,\"thi\":%.3f,\"tho\":%.3f,\"falla\":\"%s\",\"fin\":\"%s\"}",
                    (unsigned long)ms, m, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], f, r);
}
