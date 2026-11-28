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
    /* Tipos que llegan en paquetes siguientes: se reconocen y se saltan sus campos. */
    REVISAR(leer("{\"t\":\"vel\",\"vx\":0.2,\"vy\":0,\"w\":-1.5e-3}", &m) == PROTO_OK && m.tipo == MSG_VEL);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4]]}", &m) == PROTO_OK &&
            m.tipo == MSG_RUTA);
    REVISAR(leer("{\"t\":\"ruta\",\"tipo\":\"circulo\",\"R\":0.5,\"horario\":false,\"vueltas\":1,\"v\":0.3}", &m) ==
            PROTO_OK);
    REVISAR(leer("{\"t\":\"autotune\",\"ip\":\"192.168.1.10\",\"puerto\":8888}", &m) == PROTO_OK &&
            m.tipo == MSG_AUTOTUNE);
    REVISAR(leer("{\"t\":\"hb\",\"x\":{\"a\":[1,2,{\"b\":null}],\"c\":true},\"d\":\"\\\"\\\\\\/\\n\"}", &m) ==
            PROTO_OK);
    REVISAR(leer("{\"t\":\"hb\",\"x\":[[[1]]]}", &m) == PROTO_OK);
    /* Ceros de relleno al final (algunos programas los agregan). */
    const char con_ceros[] = "{\"t\":\"hb\",\"seq\":2}\0\0";
    REVISAR(proto_parsear(con_ceros, sizeof(con_ceros) - 1, &m) == PROTO_OK && m.seq == 2);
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

    float pose[6] = {0.41f, 0.02f, 0.01f, 0.42f, 0.0f, NAN};
    n = proto_tel(out, sizeof(out), 123456, "ruta", "", pose);
    REVISAR(n > 0 && strcmp(out, "{\"t\":\"tel\",\"ms\":123456,\"modo\":\"ruta\",\"x\":0.410,\"y\":0.020,\"th\":0.010,"
                                 "\"xr\":0.420,\"yr\":0.000,\"thr\":0.000,\"falla\":\"\"}") == 0);
    /* La telemetria es JSON valido para el mismo lector (su tipo no es una orden). */
    REVISAR(proto_parsear(out, (size_t)n, &m) == PROTO_ERR_TIPO);
    float ceros[6] = {0};
    n = proto_tel(out, sizeof(out), 4294967295u, "calibracion", "desborde_ctrl", ceros);
    REVISAR(n > 0 && n < 200);
}

/* Datagramas al azar: sobre todo caracteres de JSON, para llegar lejos en el lector. */
static void casos_azar(void)
{
    static const char alfabeto[] = "{}[]\":,0123456789-+.eEtrufalsn \\/bfnrtu\"thbseqmodo";
    static const char *const semillas[] = {
        "{\"t\":\"hb\",\"seq\":81}",
        "{\"t\":\"modo\",\"m\":\"teleop\",\"seq\":5}",
        "{\"t\":\"ruta\",\"tipo\":\"wp\",\"pts\":[[0,0,0,0],[1,0,0,4]]}",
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
            const char *s = semillas[rand() % 3];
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
        REVISAR(strlen(m.modo) < sizeof(m.modo));
    }
}

int main(void)
{
    casos_validos();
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
