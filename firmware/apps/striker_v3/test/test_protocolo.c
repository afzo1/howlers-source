/*
 * Pruebas en la PC del protocolo UDP/JSON de striker_v3 (main/protocolo.c).
 * Se corren con test/probar_en_pc.sh, con AddressSanitizer: ademas de los
 * casos fijos, se le pasan 300 000 datagramas al azar para comprobar que el
 * lector nunca lee ni escribe fuera de sus buffers.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "protocolo.h"

static int s_fallas;

#define REVISAR(c)                                                        \
    do {                                                                  \
        if (!(c)) {                                                       \
            printf("FALLA %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            s_fallas++;                                                   \
        }                                                                 \
    } while (0)

static proto_err_t leer(const char *s, mensaje_t *m)
{
    return proto_parsear(s, strlen(s), m);
}

static void casos_validos(void)
{
    mensaje_t m;
    REVISAR(leer("{\"t\":\"hb\",\"seq\":81}", &m) == PROTO_OK && m.tipo == MSG_LATIDO && m.con_seq && m.seq == 81);
    REVISAR(leer(" {\r\n \"seq\" : 0 ,\t\"t\" : \"hb\" } \n", &m) == PROTO_OK && m.con_seq && m.seq == 0);
    REVISAR(leer("{\"t\":\"hb\"}", &m) == PROTO_OK && !m.con_seq);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":4294967295}", &m) == PROTO_OK && m.seq == 4294967295u);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"teleop\",\"seq\":5}", &m) == PROTO_OK && m.tipo == MSG_MODO &&
            strcmp(m.modo, "teleop") == 0 && m.seq == 5);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"idle\"}", &m) == PROTO_OK && strcmp(m.modo, "idle") == 0);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"calibracion\"}", &m) == PROTO_OK);
    REVISAR(leer("{\"t\":\"parar\"}", &m) == PROTO_OK && m.tipo == MSG_PARAR);
    REVISAR(leer("{\"t\":\"rearmar\",\"seq\":7}", &m) == PROTO_OK && m.tipo == MSG_REARMAR && m.seq == 7);
    REVISAR(leer("{\"t\":\"hb\",\"x\":{\"a\":[1,2,{\"b\":null}],\"c\":true},\"d\":\"\\\"\\\\\\/\\n\"}", &m) ==
            PROTO_OK);
    REVISAR(leer("{\"t\":\"hb\",\"x\":[[[1]]]}", &m) == PROTO_OK);
    /* Ceros de relleno al final (algunos programas los agregan). */
    const char con_ceros[] = "{\"t\":\"hb\",\"seq\":2}\0\0";
    REVISAR(proto_parsear(con_ceros, sizeof(con_ceros) - 1, &m) == PROTO_OK && m.seq == 2);
}

/* vel, ruta y autotune con sus campos. */
static void casos_movimiento(void)
{
    mensaje_t m;
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0.2,\"vy\":0,\"w\":-1.5e-3,\"seq\":4}", &m) == PROTO_OK && m.tipo == MSG_VEL &&
            fabsf(m.vx - 0.2f) < 1e-6f && m.vy == 0.0f && fabsf(m.w + 1.5e-3f) < 1e-8f && m.lim == PROTO_LIM_DEFECTO &&
            m.seq == 4);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":-0.35,\"vy\":0.125,\"w\":2,\"lim\":75}", &m) == PROTO_OK && m.lim == 75 &&
            fabsf(m.vx + 0.35f) < 1e-6f && fabsf(m.vy - 0.125f) < 1e-7f && m.w == 2.0f);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":1E-1,\"vy\":0.0000001,\"w\":0}", &m) == PROTO_OK && fabsf(m.vx - 0.1f) < 1e-7f &&
            m.vy > 0.0f && m.vy < 2e-7f);
    /* un campo de otro tipo se ignora, aunque este mal */
    REVISAR(leer("{\"t\":\"hb\",\"vx\":\"a\",\"pts\":5}", &m) == PROTO_OK && m.tipo == MSG_LATIDO);

    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"L\":1.5,\"rumbo\":0,\"v\":0.3}", &m) == PROTO_OK &&
            m.tipo == MSG_RUTA && m.ruta == PROTO_RUTA_RECTA && fabsf(m.largo_m - 1.5f) < 1e-6f &&
            m.rumbo_rad == 0.0f && fabsf(m.v_m_s - 0.3f) < 1e-6f && m.lim == PROTO_LIM_DEFECTO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"L\":1,\"v\":0.2,\"lim\":40}", &m) == PROTO_OK &&
            m.rumbo_rad == 0.0f && m.lim == 40);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"L\":1,\"v\":0.2,\"rumbo\":-1.5708}", &m) == PROTO_OK &&
            fabsf(m.rumbo_rad + 1.5708f) < 1e-6f);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"circulo\",\"R\":0.5,\"horario\":false,\"vueltas\":1,\"v\":0.3}", &m) ==
                PROTO_OK &&
            m.ruta == PROTO_RUTA_CIRCULO && fabsf(m.radio_m - 0.5f) < 1e-6f && !m.horario && m.vueltas == 1);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"circulo\",\"R\":0.4,\"horario\":true,\"v\":0.2}", &m) == PROTO_OK &&
            m.horario && m.vueltas == 1);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"ocho\",\"R\":0.4,\"vueltas\":2,\"v\":0.25,\"horario\":true}", &m) ==
                PROTO_OK &&
            m.ruta == PROTO_RUTA_OCHO && m.vueltas == 2 && !m.horario);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4]]}", &m) == PROTO_OK &&
            m.ruta == PROTO_RUTA_PUNTOS && m.num_puntos == 2 && m.puntos[1][0] == 1.0f && m.puntos[1][3] == 4.0f);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[0.5,0,0,3],[0.5,0.5,1.57,6],[0,0,0,10]],"
                 "\"lim\":60}",
                 &m) == PROTO_OK &&
            m.num_puntos == 4 && fabsf(m.puntos[2][2] - 1.57f) < 1e-6f && m.lim == 60);
    /* 20 puntos caben (y en menos de 512 B) */
    char wp[PROTO_MAX_DATAGRAMA + 64];
    int k = snprintf(wp, sizeof(wp), "{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[");
    for (int i = 0; i < PROTO_MAX_PUNTOS; i++) {
        k += snprintf(wp + k, sizeof(wp) - (size_t)k, "%s[%.2f,%.2f,0,%d]", i ? "," : "", 0.05 * i, 0.01 * i, 2 * i);
    }
    k += snprintf(wp + k, sizeof(wp) - (size_t)k, "]}");
    REVISAR(k <= PROTO_MAX_DATAGRAMA && leer(wp, &m) == PROTO_OK && m.num_puntos == PROTO_MAX_PUNTOS &&
            fabsf(m.puntos[19][0] - 0.95f) < 1e-6f && m.puntos[19][3] == 38.0f);

    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"puerto\":8888}", &m) == PROTO_OK &&
            m.tipo == MSG_AUTOTUNE && m.ip == (192u | (168u << 8) | (1u << 16) | (10u << 24)) && m.puerto == 8888 &&
            m.escala == 1.0f && m.lim == 0 && !m.solo_datos);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"10.0.0.7\",\"escala\":0.7,\"lim\":40,\"solo_datos\":true}", &m) ==
                PROTO_OK &&
            m.puerto == 0 && fabsf(m.escala - 0.7f) < 1e-6f && m.lim == 40 && m.solo_datos);

    /* Campos que faltan, de otra clase o fuera de rango: CAMPO y el nombre del campo. */
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0.2,\"vy\":0}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "w") == 0);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":\"0.2\",\"vy\":0,\"w\":0}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "vx") == 0);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":11,\"vy\":0,\"w\":0}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "vx") == 0);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":1e999,\"vy\":0,\"w\":0}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "vx") == 0);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0,\"vy\":0,\"w\":0,\"vx\":0}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "vx") == 0);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0,\"vy\":0,\"w\":0,\"lim\":0}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "lim") == 0);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0,\"vy\":0,\"w\":0,\"lim\":50.5}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0,\"vy\":0,\"w\":0,\"lim\":101}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"L\":1,\"v\":0.2}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "tipo") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"espiral\",\"L\":1,\"v\":0.2}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"v\":0.2}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "L") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"L\":-1,\"v\":0.2}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"L\":1}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "v") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"recta\",\"L\":1,\"v\":0}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"circulo\",\"L\":1,\"v\":0.2}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "R") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"circulo\",\"R\":0.5,\"v\":0.2,\"horario\":1}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "horario") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"ocho\",\"R\":0.5,\"v\":0.2,\"vueltas\":0}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "vueltas") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"ocho\",\"R\":0.5,\"v\":0.2,\"vueltas\":1.5}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\"}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "pts") == 0);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0]]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0]]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4,5]]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,\"a\",0,4]]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[]]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],5]}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":{\"a\":1}}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4]}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4],]}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,]]}", &m) == PROTO_ERR_JSON);
    k = snprintf(wp, sizeof(wp), "{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[");
    for (int i = 0; i <= PROTO_MAX_PUNTOS; i++) {
        k += snprintf(wp + k, sizeof(wp) - (size_t)k, "%s[0,0,0,%d]", i ? "," : "", i);
    }
    snprintf(wp + k, sizeof(wp) - (size_t)k, "]}");
    REVISAR(leer(wp, &m) == PROTO_ERR_CAMPO && m.num_puntos == PROTO_MAX_PUNTOS); /* 21 puntos */
    REVISAR(leer("{\"t\":\"autotune\",\"puerto\":8888}", &m) == PROTO_ERR_CAMPO && strcmp(m.campo, "ip") == 0);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.256\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10 \"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"0.0.0.0\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"1.2.3.4.5\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"0192.1.1.1\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"puerto\":0}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "puerto") == 0);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"puerto\":65536}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"escala\":0}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "escala") == 0);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"solo_datos\":\"si\"}", &m) == PROTO_ERR_CAMPO &&
            strcmp(m.campo, "solo_datos") == 0);
}

static void casos_invalidos(void)
{
    mensaje_t m;
    REVISAR(leer("", &m) == PROTO_ERR_LARGO);
    REVISAR(proto_parsear(NULL, 3, &m) == PROTO_ERR_LARGO);
    REVISAR(leer("[]", &m) == PROTO_ERR_JSON);
    REVISAR(leer("hb", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\"", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\"}x", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\" \"hb\"}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{t:\"hb\"}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":01}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":1.}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",\"x\":tru}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",\"x\":\"\\q\"}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",\"x\":\"\\u12g4\"}", &m) == PROTO_ERR_JSON);
    REVISAR(leer("{\"t\":\"hb\",\"x\":[[[[[[[[[[1]]]]]]]]]]}", &m) == PROTO_ERR_JSON); /* 10 niveles */
    const char nul_en_cadena[] = "{\"t\":\"h\0b\"}";
    REVISAR(proto_parsear(nul_en_cadena, sizeof(nul_en_cadena) - 1, &m) == PROTO_ERR_JSON);

    REVISAR(leer("{\"seq\":3}", &m) == PROTO_ERR_SIN_TIPO && m.con_seq && m.seq == 3);
    REVISAR(leer("{}", &m) == PROTO_ERR_SIN_TIPO);
    REVISAR(leer("{\"t\":\"volar\",\"seq\":9}", &m) == PROTO_ERR_TIPO && m.con_seq && m.seq == 9);
    REVISAR(leer("{\"t\":\"hbhbhbhbhbhbhbhbhbhb\"}", &m) == PROTO_ERR_TIPO);
    REVISAR(leer("{\"t\":\"h\\u0062\"}", &m) == PROTO_ERR_TIPO); /* los escapes \u no arman nombres */
    REVISAR(leer("{\"t\":\"tel\"}", &m) == PROTO_ERR_TIPO);

    REVISAR(leer("{\"t\":5}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"t\":\"parar\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":1,\"seq\":2}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":4294967296}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":99999999999999999999999}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":-1}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":1.5}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":1e2}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"hb\",\"seq\":\"3\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"modo\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"volar\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"falla\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"boot\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"modo\",\"m\":\"teleopteleopteleop\"}", &m) == PROTO_ERR_CAMPO);
    REVISAR(leer("{\"t\":\"modo\",\"m\":3}", &m) == PROTO_ERR_CAMPO);

    /* Largo: 512 B se aceptan, 513 no. */
    char grande[600];
    memset(grande, ' ', sizeof(grande));
    memcpy(grande, "{\"t\":\"hb\"}", 10);
    REVISAR(proto_parsear(grande, 512, &m) == PROTO_OK);
    REVISAR(proto_parsear(grande, 513, &m) == PROTO_ERR_LARGO);
}

static void casos_respuestas(void)
{
    char out[256];
    mensaje_t m;
    int n = proto_ack(out, sizeof(out), true, 81, true, "");
    REVISAR(n > 0 && strcmp(out, "{\"t\":\"ack\",\"seq\":81,\"ok\":true,\"err\":\"\"}") == 0);
    n = proto_ack(out, sizeof(out), false, 0, false, "sin \"latido\"\n");
    REVISAR(strcmp(out, "{\"t\":\"ack\",\"ok\":false,\"err\":\"sin ?latido??\"}") == 0);
    n = proto_ack(out, sizeof(out), true, 3, false, NULL);
    REVISAR(strcmp(out, "{\"t\":\"ack\",\"seq\":3,\"ok\":false,\"err\":\"\"}") == 0);
    /* Si no cabe, snprintf trunca y avisa con el largo que hacia falta. */
    char corto[10];
    n = proto_ack(corto, sizeof(corto), true, 81, true, "");
    REVISAR(n >= (int)sizeof(corto) && strlen(corto) == sizeof(corto) - 1);

    float pose[8] = {0.41f, 0.02f, 0.01f, 0.42f, 0.0f, NAN, 0.012f, -0.5f};
    n = proto_tel(out, sizeof(out), 123456, "ruta", "", "", pose);
    REVISAR(n > 0 && strcmp(out, "{\"t\":\"tel\",\"ms\":123456,\"modo\":\"ruta\",\"x\":0.410,\"y\":0.020,\"th\":0.010,"
                                 "\"xr\":0.420,\"yr\":0.000,\"thr\":0.000,\"thi\":0.012,\"tho\":-0.500,"
                                 "\"falla\":\"\",\"fin\":\"\"}") == 0);
    /* La telemetria es JSON valido para el mismo lector (su tipo no es una orden). */
    REVISAR(proto_parsear(out, (size_t)n, &m) == PROTO_ERR_TIPO);
    float extremos[8] = {-10.0f, 10.0f, -3.142f, -10.0f, 10.0f, 3.142f, -3.142f, 3.142f};
    n = proto_tel(out, sizeof(out), 4294967295u, "calibracion", "desborde_ctrl", "estimador", extremos);
    REVISAR(n > 0 && n < 256 && strstr(out, "\"fin\":\"estimador\"}") != NULL); /* cabe en el buffer de 256 B */
}

/* Datagramas al azar: sobre todo caracteres de JSON, para llegar lejos en el lector. */
static void casos_azar(void)
{
    static const char alfabeto[] = "{}[]\":,0123456789-+.eEtrufalsn \\/bfnrtu\"thbseqmodo";
    static const char *const semillas[] = {
        "{\"t\":\"hb\",\"seq\":81}",
        "{\"t\":\"modo\",\"m\":\"teleop\",\"seq\":5}",
        "{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4]]}",
        "{\"t\":\"vel\",\"vx\":0.2,\"vy\":-1e-2,\"w\":0.5,\"lim\":50}",
        "{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"escala\":0.7}",
    };
    char buf[PROTO_MAX_DATAGRAMA + 8];
    mensaje_t m;
    srand(12345);
    for (int i = 0; i < 300000; i++) {
        size_t largo;
        if (i % 2 == 0) {
            largo = (size_t)(rand() % (int)sizeof(buf));
            for (size_t k = 0; k < largo; k++) {
                buf[k] = (rand() % 4 == 0) ? (char)(rand() % 256) : alfabeto[rand() % (int)(sizeof(alfabeto) - 1)];
            }
        } else {
            const char *s = semillas[rand() % 5];
            largo = strlen(s);
            memcpy(buf, s, largo);
            int cambios = 1 + rand() % 3;
            for (int k = 0; k < cambios; k++) {
                buf[rand() % (int)largo] = alfabeto[rand() % (int)(sizeof(alfabeto) - 1)];
            }
            largo = (size_t)(rand() % (int)(largo + 1)); /* tambien cortado */
        }
        proto_err_t e = proto_parsear(buf, largo, &m);
        if (e == PROTO_OK) {
            REVISAR(m.tipo != MSG_DESCONOCIDO);
        }
        REVISAR(strlen(m.modo) < sizeof(m.modo) && strlen(m.campo) < sizeof(m.campo));
        REVISAR(m.num_puntos >= 0 && m.num_puntos <= PROTO_MAX_PUNTOS);
    }
}

int main(void)
{
    casos_validos();
    casos_movimiento();
    casos_invalidos();
    casos_respuestas();
    casos_azar();
    if (s_fallas) {
        printf("test_protocolo: %d fallas\n", s_fallas);
        return 1;
    }
    printf("test_protocolo: todo bien\n");
    return 0;
}
