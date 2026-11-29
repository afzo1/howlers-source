/*
 * Striker v3 - socket del cliente del servidor de autotuning (P5b).
 * Ver autotune_client.h. Lo usa solo T_autotune (Core 0).
 */
#include <errno.h>
#include <fcntl.h>
#include <string.h>

#include "autotune_client.h"
#include "lwip/sockets.h"

#define TROZO_ESPERA_MS 200

static void poner_espera(int s, int opcion, uint32_t ms)
{
    struct timeval tv = {.tv_sec = (time_t)(ms / 1000u), .tv_usec = (suseconds_t)((ms % 1000u) * 1000u)};
    setsockopt(s, SOL_SOCKET, opcion, &tv, sizeof(tv));
}

int at_conectar(uint32_t ip, uint16_t puerto, uint32_t espera_ms, uint32_t envio_ms)
{
    int s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s < 0) {
        return -1;
    }
    /* connect sin bloquear, para poder ponerle plazo. */
    const int banderas = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, banderas | O_NONBLOCK);
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_port = htons(puerto);
    a.sin_addr.s_addr = ip;
    int r = connect(s, (struct sockaddr *)&a, sizeof(a));
    if (r != 0) {
        if (errno != EINPROGRESS) {
            close(s);
            return -1;
        }
        fd_set escribir;
        FD_ZERO(&escribir);
        FD_SET(s, &escribir);
        struct timeval tv = {.tv_sec = (time_t)(espera_ms / 1000u),
                             .tv_usec = (suseconds_t)((espera_ms % 1000u) * 1000u)};
        int error = 0;
        socklen_t largo = sizeof(error);
        if (select(s + 1, NULL, &escribir, NULL, &tv) <= 0 ||
            getsockopt(s, SOL_SOCKET, SO_ERROR, &error, &largo) != 0 || error != 0) {
            close(s);
            return -1;
        }
    }
    fcntl(s, F_SETFL, banderas);
    poner_espera(s, SO_SNDTIMEO, envio_ms);
    int uno = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &uno, sizeof(uno)); /* el pedido de 8 B sale enseguida */
    return s;
}

bool at_enviar(int s, const void *datos, size_t n)
{
    const uint8_t *p = (const uint8_t *)datos;
    while (n > 0) {
        int k = send(s, p, n, 0);
        if (k <= 0) {
            return false; /* error o vencio SO_SNDTIMEO */
        }
        p += k;
        n -= (size_t)k;
    }
    return true;
}

/* Lee n bytes completos en trozos de 200 ms. 0, -1, -2 o -3 como
 * at_recibir_respuesta. */
static int leer(int s, uint8_t *p, size_t n, uint32_t *esperado_ms, uint32_t espera_ms, volatile bool *cortar)
{
    while (n > 0) {
        if (cortar != NULL && *cortar) {
            return -3;
        }
        int k = recv(s, p, n, 0);
        if (k > 0) {
            p += k;
            n -= (size_t)k;
            continue;
        }
        if (k == 0) {
            return -1; /* el servidor cerro */
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            return -1;
        }
        *esperado_ms += TROZO_ESPERA_MS;
        if (*esperado_ms >= espera_ms) {
            return -2;
        }
    }
    return 0;
}

int at_recibir_respuesta(int s, at_respuesta_t *r, uint32_t espera_ms, volatile bool *cortar)
{
    poner_espera(s, SO_RCVTIMEO, TROZO_ESPERA_MS);
    uint32_t esperado = 0;
    for (;;) {
        uint8_t b[AT_CABECERA];
        int e = leer(s, b, sizeof(b), &esperado, espera_ms, cortar);
        if (e != 0) {
            return e;
        }
        at_cabecera_t c;
        at_leer_cabecera(b, &c);
        if (c.tipo == AT_PID_RESPONSE) {
            if (c.largo != AT_RESPUESTA) {
                return -1;
            }
            uint8_t contenido[AT_RESPUESTA];
            e = leer(s, contenido, sizeof(contenido), &esperado, espera_ms, cortar);
            if (e != 0) {
                return e;
            }
            return at_leer_respuesta(&c, contenido, r) ? 0 : -1;
        }
        /* ACK (u otro mensaje): se descarta su contenido. */
        uint8_t basura[64];
        size_t resta = c.largo;
        while (resta > 0) {
            size_t k = resta < sizeof(basura) ? resta : sizeof(basura);
            e = leer(s, basura, k, &esperado, espera_ms, cortar);
            if (e != 0) {
                return e;
            }
            resta -= k;
        }
    }
}

void at_descartar_entrada(int s)
{
    if (s < 0) {
        return;
    }
    uint8_t basura[64];
    /* Como mucho 16 lecturas: los acuses son cortos y llega uno por lote. */
    for (int i = 0; i < 16; ++i) {
        if (recv(s, basura, sizeof(basura), MSG_DONTWAIT) <= 0) {
            return; /* no hay mas (si el servidor cerro, lo vera el proximo envio) */
        }
    }
}

void at_cerrar_ordenado(int s, uint32_t espera_ms)
{
    if (s < 0) {
        return;
    }
    shutdown(s, SHUT_WR); /* FIN: el servidor lee todo lo enviado y cierra */
    poner_espera(s, SO_RCVTIMEO, TROZO_ESPERA_MS);
    uint8_t basura[64];
    uint32_t esperado = 0;
    for (;;) {
        int k = recv(s, basura, sizeof(basura), 0);
        if (k > 0) {
            continue;
        }
        if (k == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
            break; /* el servidor cerro (o el socket fallo) */
        }
        esperado += TROZO_ESPERA_MS;
        if (esperado >= espera_ms) {
            break;
        }
    }
    close(s);
}

void at_cerrar(int s)
{
    if (s >= 0) {
        shutdown(s, SHUT_RDWR);
        close(s);
    }
}
