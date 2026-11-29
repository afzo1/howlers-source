/*
 * Prueba en la PC de tm151_protocolo.c contra la biblioteca del fabricante
 * (v1_striker1: EasyProfile, EasyProtocol y EasyObjectDictionary), la misma
 * que usan robot-mov y striker_hw_test.
 *
 *  1. CRC-16 Modbus con el valor de referencia de "123456789" (0x4B37).
 *  2. El pedido de angulos, byte a byte igual al de EasyProfile_C_Interface_TX_Request.
 *  3. 3000 respuestas de angulos armadas por el fabricante (valores al azar y
 *     casos especiales): el decodificador da los mismos bits que el lector del
 *     fabricante (EasyProfile_C_Interface_RX, alimentado byte a byte).
 *  4. Bytes sueltos antes de la trama, tramas cortadas, un bit cambiado en
 *     cada posicion, tramas de otro comando y dos tramas seguidas: los dos
 *     lectores aceptan y rechazan lo mismo.
 *
 * Uso: test/probar_en_pc.sh
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "EasyProfile.h"
#include "EasyProtocol.h"
#include "tm151_protocolo.h"

static int s_fallas;
static int s_revisiones;

#define REVISAR(c, ...)                                         \
    do {                                                        \
        s_revisiones++;                                         \
        if (!(c)) {                                             \
            s_fallas++;                                         \
            printf("FALLA (%s:%d): ", __FILE__, __LINE__);      \
            printf(__VA_ARGS__);                                \
            printf("\n");                                       \
        }                                                       \
    } while (0)

/* Generador congruencial: los mismos numeros en cada corrida. */
static uint32_t s_semilla = 20261128u;
static uint32_t azar(void)
{
    s_semilla = s_semilla * 1664525u + 1013904223u;
    return s_semilla;
}

static float float_de_bits(uint32_t u)
{
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static bool mismos_bits(float a, float b)
{
    return memcmp(&a, &b, sizeof(a)) == 0;
}

/* Respuesta de angulos armada con la biblioteca del fabricante. */
static int armar_rpy(uint32_t marca, float alabeo, float cabeceo, float rumbo, unsigned de, unsigned para,
                     unsigned qos, uint8_t *out)
{
    Ep_RPY m;
    memset(&m, 0, sizeof(m));
    m.header.cmd = EP_CMD_RPY_;
    m.header.qos = qos;
    m.header.fromId = de;
    m.header.toId = para;
    m.timeStamp = marca;
    m.roll = alabeo;
    m.pitch = cabeceo;
    m.yaw = rumbo;
    char *paquete = NULL;
    int largo = 0;
    if (EasyProtocol_CreateOutputPackage((char *)&m, (int)sizeof(m), &paquete, &largo) != EP_SUCC_) {
        return -1;
    }
    memcpy(out, paquete, (size_t)largo);
    return largo;
}

/* Trama de otro comando (Ep_Status), tambien armada por el fabricante. */
static int armar_status(uint8_t *out)
{
    Ep_Status s;
    memset(&s, 0, sizeof(s));
    s.header.cmd = EP_CMD_STATUS_;
    s.header.fromId = 0x123;
    s.header.toId = EP_ID_HOST_;
    s.timeStamp = 777u;
    s.temperature = 31.5f;
    s.updateRate = 400;
    char *paquete = NULL;
    int largo = 0;
    if (EasyProtocol_CreateOutputPackage((char *)&s, (int)sizeof(s), &paquete, &largo) != EP_SUCC_) {
        return -1;
    }
    memcpy(out, paquete, (size_t)largo);
    return largo;
}

/* Lector del fabricante, byte a byte, como llegan por la UART. Devuelve
 * cuantas respuestas de angulos completo; la ultima queda en *ultima. */
static int fabricante_leer(const uint8_t *b, size_t n, Ep_RPY *ultima)
{
    int completas = 0;
    for (size_t i = 0; i < n; i++) {
        Ep_Header h;
        char c = (char)b[i];
        if (EasyProfile_C_Interface_RX(&c, 1, &h) == EP_SUCC_ && h.cmd == EP_CMD_RPY_) {
            completas++;
            *ultima = ep_RPY;
        }
    }
    return completas;
}

/* El lector del fabricante guarda estado entre llamadas: tras una trama
 * rota, se le da una trama buena de relleno para que vuelva a empezar. */
static void fabricante_reiniciar(void)
{
    uint8_t t[32];
    int n = armar_rpy(1, 0.0f, 0.0f, 0.0f, 1, 2, 0, t);
    Ep_RPY basura;
    for (int k = 0; k < 3; k++) {
        if (fabricante_leer(t, (size_t)n, &basura) == 1) {
            return;
        }
    }
}

static void prueba_crc(void)
{
    const uint8_t texto[] = "123456789";
    REVISAR(tm151_crc16(texto, 9) == 0x4B37u, "CRC de '123456789' = 0x%04X, se esperaba 0x4B37",
            (unsigned)tm151_crc16(texto, 9));
}

static void prueba_pedido(void)
{
    char *tx = NULL;
    int ntx = 0;
    int r = EasyProfile_C_Interface_TX_Request(EP_ID_BROADCAST_, EP_CMD_RPY_, &tx, &ntx);
    uint8_t mio[TM151_LARGO_PEDIDO];
    size_t n = tm151_armar_pedido_rpy(mio);
    REVISAR(r == EP_SUCC_ && ntx == TM151_LARGO_PEDIDO, "el fabricante armo %d B (resultado %d)", ntx, r);
    REVISAR(n == TM151_LARGO_PEDIDO && memcmp(tx, mio, n) == 0, "el pedido no coincide con el del fabricante");
    const uint8_t esperado[11] = {0xAA, 0x55, 0x08, 0x0C, 0x08, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00};
    REVISAR(memcmp(mio, esperado, sizeof(esperado)) == 0, "el pedido no empieza con AA 55 08 0C 08 00 00 23 00 00 00");
    printf("Pedido de angulos (13 B):");
    for (size_t i = 0; i < n; i++) {
        printf(" %02X", mio[i]);
    }
    printf("\n");
}

static void comparar(const tm151_rpy_t *m, const Ep_RPY *f, const char *caso)
{
    REVISAR(m->marca_us == f->timeStamp, "%s: marca %u frente a %u", caso, (unsigned)m->marca_us,
            (unsigned)f->timeStamp);
    REVISAR(mismos_bits(m->alabeo_gr, f->roll), "%s: alabeo distinto", caso);
    REVISAR(mismos_bits(m->cabeceo_gr, f->pitch), "%s: cabeceo distinto", caso);
    REVISAR(mismos_bits(m->rumbo_gr, f->yaw), "%s: rumbo distinto", caso);
    REVISAR(m->qos == f->header.qos && m->de_id == f->header.fromId && m->para_id == f->header.toId,
            "%s: encabezado distinto", caso);
}

static void prueba_respuestas(void)
{
    const float especiales[] = {0.0f, -0.0f, 180.0f, -180.0f, 359.99f, 90.0f, -90.0f, 1e-30f, 3.4e38f, NAN, INFINITY};
    const int n_esp = (int)(sizeof(especiales) / sizeof(especiales[0]));
    int buenas = 0;
    for (int k = 0; k < 3000; k++) {
        float a, b, c;
        if (k < n_esp * 3) {
            a = especiales[k % n_esp];
            b = especiales[(k / 2) % n_esp];
            c = especiales[(k / 3) % n_esp];
        } else if (k % 2) {
            a = float_de_bits(azar()); /* cualquier patron de bits */
            b = float_de_bits(azar());
            c = float_de_bits(azar());
        } else {
            a = (float)((int32_t)(azar() % 36000u) - 18000) / 100.0f;
            b = (float)((int32_t)(azar() % 18000u) - 9000) / 100.0f;
            c = (float)(azar() % 36000u) / 100.0f;
        }
        uint32_t marca = azar();
        unsigned de = azar() & 0x7FFu, para = azar() & 0x7FFu, qos = azar() & 0x7u;
        uint8_t t[32];
        int n = armar_rpy(marca, a, b, c, de, para, qos, t);
        REVISAR(n == TM151_LARGO_RPY, "respuesta de %d B", n);
        tm151_rpy_t m;
        size_t inicio = 99, faltan = 99;
        tm151_resultado_t r = tm151_buscar_rpy(t, (size_t)n, &m, &inicio, &faltan);
        Ep_RPY f;
        int completas = fabricante_leer(t, (size_t)n, &f);
        REVISAR(r == TM151_OK && inicio == 0 && faltan == 0, "caso %d: %s", k, tm151_resultado_texto(r));
        REVISAR(completas == 1, "caso %d: el fabricante leyo %d respuestas", k, completas);
        if (r == TM151_OK && completas == 1) {
            comparar(&m, &f, "respuesta");
            buenas++;
        }
    }
    printf("Respuestas iguales al fabricante: %d de 3000\n", buenas);
}

static void prueba_bytes_antes(void)
{
    for (int k = 1; k <= 20; k++) {
        uint8_t b[64];
        for (int i = 0; i < k; i++) {
            uint8_t v = (uint8_t)azar();
            b[i] = (v == TM151_CABECERA_1) ? 0x11 : v; /* sin AA: no debe parecer una cabecera */
        }
        int n = armar_rpy(1000u + (uint32_t)k, 1.5f, -2.5f, 123.25f, 5, 2, 0, b + k);
        tm151_rpy_t m;
        size_t inicio = 0, faltan = 0;
        /* Lo que entrega una lectura de 25 B: la trama queda cortada en k bytes. */
        tm151_resultado_t r = tm151_buscar_rpy(b, TM151_LARGO_RPY, &m, &inicio, &faltan);
        REVISAR(r == TM151_INCOMPLETA && inicio == (size_t)k && faltan == (size_t)k,
                "%d bytes antes, lectura de 25: %s, inicio %zu, faltan %zu", k, tm151_resultado_texto(r), inicio,
                faltan);
        /* Con los bytes que faltaban, la trama sale bien. */
        r = tm151_buscar_rpy(b, (size_t)(k + n), &m, &inicio, &faltan);
        Ep_RPY f;
        int completas = fabricante_leer(b, (size_t)(k + n), &f);
        REVISAR(r == TM151_OK && inicio == (size_t)k, "%d bytes antes: %s", k, tm151_resultado_texto(r));
        REVISAR(completas == 1, "%d bytes antes: el fabricante leyo %d", k, completas);
        if (r == TM151_OK && completas == 1) {
            comparar(&m, &f, "bytes antes");
        }
    }
}

static void prueba_cortadas(void)
{
    uint8_t t[32];
    int n = armar_rpy(42u, 10.0f, 20.0f, 30.0f, 7, 2, 1, t);
    for (int m = 0; m < n; m++) {
        size_t inicio = 99, faltan = 99;
        tm151_resultado_t r = tm151_buscar_rpy(t, (size_t)m, NULL, &inicio, &faltan);
        if (m == 0) {
            REVISAR(r == TM151_SIN_CABECERA && faltan == 0, "0 B: %s", tm151_resultado_texto(r));
        } else if (m == 1) {
            REVISAR(r == TM151_SIN_CABECERA && inicio == 0 && faltan == 1, "1 B (AA): %s, faltan %zu",
                    tm151_resultado_texto(r), faltan);
        } else {
            REVISAR(r == TM151_INCOMPLETA && inicio == 0 && faltan == (size_t)(n - m), "%d B: %s, faltan %zu", m,
                    tm151_resultado_texto(r), faltan);
        }
    }
}

static void prueba_bit_cambiado(void)
{
    uint8_t t[32];
    int n = armar_rpy(0x01020304u, 45.0f, -12.5f, 271.75f, 9, 2, 3, t);
    int crc_malos = 0;
    for (int pos = 0; pos < n; pos++) {
        for (int bit = 0; bit < 8; bit++) {
            uint8_t c[32];
            memcpy(c, t, (size_t)n);
            c[pos] ^= (uint8_t)(1u << bit);
            tm151_rpy_t m;
            tm151_resultado_t r = tm151_buscar_rpy(c, (size_t)n, &m, NULL, NULL);
            Ep_RPY f;
            int completas = fabricante_leer(c, (size_t)n, &f);
            REVISAR(r != TM151_OK, "bit %d del byte %d cambiado: se acepto", bit, pos);
            REVISAR(completas == 0, "bit %d del byte %d cambiado: el fabricante la acepto", bit, pos);
            if (pos >= 3) {
                REVISAR(r == TM151_CRC_MALO, "bit %d del byte %d: %s", bit, pos, tm151_resultado_texto(r));
                crc_malos += (r == TM151_CRC_MALO);
            }
            fabricante_reiniciar();
        }
    }
    printf("Un bit cambiado: %d tramas con CRC malo de %d (bytes 3 a 24), ninguna aceptada\n", crc_malos,
           (n - 3) * 8);
}

static void prueba_otras_tramas(void)
{
    /* Ep_Status completo y valido: no es de angulos. */
    uint8_t s[96];
    int ns = armar_status(s);
    tm151_resultado_t r = tm151_buscar_rpy(s, (size_t)ns, NULL, NULL, NULL);
    Ep_RPY f;
    REVISAR(r == TM151_OTRA_TRAMA, "Ep_Status: %s", tm151_resultado_texto(r));
    REVISAR(fabricante_leer(s, (size_t)ns, &f) == 0, "Ep_Status: el fabricante lo leyo como angulos");

    /* El propio pedido (comando 12): tampoco. */
    uint8_t p[TM151_LARGO_PEDIDO];
    tm151_armar_pedido_rpy(p);
    r = tm151_buscar_rpy(p, sizeof(p), NULL, NULL, NULL);
    REVISAR(r == TM151_OTRA_TRAMA, "pedido: %s", tm151_resultado_texto(r));

    /* Comando 35 con 24 B de carga (CRC bien): el fabricante la descarta por el largo. */
    uint8_t carga[24] = {0};
    carga[0] = TM151_CMD_RPY;
    uint8_t l[40];
    l[0] = 0xAA;
    l[1] = 0x55;
    l[2] = sizeof(carga);
    memcpy(&l[3], carga, sizeof(carga));
    uint16_t crc = tm151_crc16(&l[2], sizeof(carga) + 1);
    l[3 + sizeof(carga)] = (uint8_t)crc;
    l[4 + sizeof(carga)] = (uint8_t)(crc >> 8);
    size_t nl = 5 + sizeof(carga);
    r = tm151_buscar_rpy(l, nl, NULL, NULL, NULL);
    REVISAR(r == TM151_OTRA_TRAMA, "RPY de 24 B: %s", tm151_resultado_texto(r));
    REVISAR(fabricante_leer(l, nl, &f) == 0, "RPY de 24 B: el fabricante la acepto");
    fabricante_reiniciar();

    /* Ep_Status y despues una respuesta de angulos: se encuentra la segunda. */
    uint8_t dos[128];
    memcpy(dos, s, (size_t)ns);
    int n2 = armar_rpy(5u, 1.0f, 2.0f, 3.0f, 4, 2, 0, dos + ns);
    tm151_rpy_t m;
    size_t inicio = 0;
    r = tm151_buscar_rpy(dos, (size_t)(ns + n2), &m, &inicio, NULL);
    int completas = fabricante_leer(dos, (size_t)(ns + n2), &f);
    REVISAR(r == TM151_OK && inicio == (size_t)ns, "Ep_Status + angulos: %s, inicio %zu", tm151_resultado_texto(r),
            inicio);
    REVISAR(completas == 1, "Ep_Status + angulos: el fabricante leyo %d", completas);
    if (r == TM151_OK && completas == 1) {
        comparar(&m, &f, "segunda trama");
    }

    /* Una trama con CRC malo y despues una buena: se encuentra la buena. */
    uint8_t mala[64];
    int nm = armar_rpy(6u, 4.0f, 5.0f, 6.0f, 4, 2, 0, mala);
    mala[10] ^= 0x40;
    int nb = armar_rpy(7u, 7.0f, 8.0f, 9.0f, 4, 2, 0, mala + nm);
    r = tm151_buscar_rpy(mala, (size_t)(nm + nb), &m, &inicio, NULL);
    completas = fabricante_leer(mala, (size_t)(nm + nb), &f);
    REVISAR(r == TM151_OK && inicio == (size_t)nm && m.marca_us == 7u, "mala + buena: %s",
            tm151_resultado_texto(r));
    REVISAR(completas == 1 && f.timeStamp == 7u, "mala + buena: el fabricante leyo %d", completas);
}

int main(void)
{
    EasyProfile_C_Interface_Init();
    prueba_crc();
    prueba_pedido();
    prueba_respuestas();
    prueba_bytes_antes();
    prueba_cortadas();
    prueba_bit_cambiado();
    prueba_otras_tramas();
    if (s_fallas) {
        printf("tm151_protocolo: %d de %d revisiones FALLARON\n", s_fallas, s_revisiones);
        return 1;
    }
    printf("tm151_protocolo: %d revisiones, todas bien (igual que EasyProfile)\n", s_revisiones);
    return 0;
}
