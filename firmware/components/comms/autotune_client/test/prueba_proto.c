/*
 * Prueba en la PC de los mensajes del cliente de autotuning (P5b): CRC32 de
 * zlib, lote de muestras, pedido de inferencia y respuesta con las ganancias.
 * Uso: firmware/components/comms/autotune_client/test/probar_en_pc.sh
 * (con un archivo como argumento, deja ahi un lote de 2 muestras para revisarlo
 * con el lector de data_logger_server.py).
 */
#include <stdio.h>
#include <string.h>

#include "autotune_client.h"

static int g_fallas = 0;

static void revisar(int ok, const char *que)
{
    if (!ok) {
        printf("FALLA: %s\n", que);
        g_fallas++;
    }
}

int main(int argc, char **argv)
{
    revisar(at_crc32("123456789", 9) == 0xCBF43926u, "CRC32 de zlib (valor de control 0xCBF43926)");
    revisar(at_crc32("", 0) == 0u, "CRC32 de nada = 0");

    /* Dos muestras de 64 B: tiempo y 15 floats. */
    uint8_t m[2][AT_MUESTRA];
    for (int k = 0; k < 2; k++) {
        uint32_t t = 1000u + (uint32_t)k;
        memcpy(&m[k][0], &t, 4);
        for (int i = 0; i < 15; i++) {
            float f = (float)(k * 100 + i) * 0.5f;
            memcpy(&m[k][4 + 4 * i], &f, 4);
        }
    }
    uint8_t buf[AT_CABECERA + 4 + AT_LOTE_MAX * AT_MUESTRA];
    size_t n = at_armar_lote(buf, sizeof(buf), 7, m, 2);
    revisar(n == 8 + 4 + 128, "lote de 2 muestras: 140 B");
    at_cabecera_t c;
    at_leer_cabecera(buf, &c);
    revisar(c.tipo == AT_DATA_BATCH && c.version == 1 && c.largo == 132, "cabecera del lote");
    revisar(c.crc == at_crc32(buf + 8, 132), "CRC del contenido del lote");
    uint16_t cuenta, sec;
    memcpy(&cuenta, buf + 8, 2);
    memcpy(&sec, buf + 10, 2);
    revisar(cuenta == 2 && sec == 7, "numero de muestras y secuencia");
    revisar(memcmp(buf + 12, m, sizeof(m)) == 0, "muestras tal cual");
    revisar(at_armar_lote(buf, sizeof(buf), 0, m, 0) == 0, "lote vacio: no");
    revisar(at_armar_lote(buf, sizeof(buf), 0, m, AT_LOTE_MAX + 1) == 0, "mas de 100 muestras: no");
    revisar(at_armar_lote(buf, 100, 0, m, 2) == 0, "no cabe: no");
    static uint8_t cien[AT_LOTE_MAX][AT_MUESTRA];
    size_t lleno = at_armar_lote(buf, sizeof(buf), 1, cien, AT_LOTE_MAX);
    revisar(lleno == 8 + 4 + 6400, "lote de 100 muestras: 6412 B");

    if (argc > 1) {
        FILE *f = fopen(argv[1], "wb");
        if (f != NULL) {
            n = at_armar_lote(buf, sizeof(buf), 7, m, 2);
            fwrite(buf, 1, n, f);
            fclose(f);
        }
    }

    uint8_t p[AT_CABECERA];
    at_armar_pedido(p);
    at_leer_cabecera(p, &c);
    revisar(c.tipo == AT_INFERENCE_REQUEST && c.version == 1 && c.largo == 0 && c.crc == 0, "pedido de inferencia");

    /* Respuesta: Kp, Ki, Kd de R, L, B, iteracion 1, convergio 0. */
    uint8_t r[AT_RESPUESTA];
    float g[9] = {8.38f, 6.53f, 3.57f, 0.05f, 0.08f, 0.09f, 0.008f, 0.013f, 0.016f};
    memcpy(r, g, 36);
    r[36] = 1;
    r[37] = 0;
    at_cabecera_t cr = {.tipo = AT_PID_RESPONSE, .version = 1, .largo = AT_RESPUESTA, .crc = at_crc32(r, AT_RESPUESTA)};
    at_respuesta_t res;
    revisar(at_leer_respuesta(&cr, r, &res), "respuesta buena");
    revisar(res.kp[0] == 8.38f && res.kp[2] == 3.57f && res.ki[1] == 0.08f && res.kd[2] == 0.016f &&
                res.iteracion == 1 && res.convergio == 0,
            "ganancias en el orden del banco");
    r[5] ^= 1;
    revisar(!at_leer_respuesta(&cr, r, &res), "un bit cambiado: se rechaza");
    r[5] ^= 1;
    cr.largo = 37;
    revisar(!at_leer_respuesta(&cr, r, &res), "largo distinto: se rechaza");
    cr.largo = AT_RESPUESTA;
    cr.tipo = AT_ACK;
    revisar(!at_leer_respuesta(&cr, r, &res), "otro tipo: se rechaza");

    if (g_fallas) {
        printf("prueba_proto: %d fallas\n", g_fallas);
        return 1;
    }
    printf("prueba_proto: todo bien\n");
    return 0;
}
