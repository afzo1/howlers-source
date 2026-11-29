/*
 * Prueba de la IMU TM151 de Striker 1.
 *
 * La TM151 responde a solicitudes: no basta con escuchar. Igual que robot-mov,
 * este codigo usa la biblioteca EasyProfile del fabricante
 * (components/sensors/tm151/v1_striker1) para pedir los angulos (EP_CMD_RPY_)
 * y para decodificar la respuesta. Solo se compilan los archivos del protocolo,
 * no EasyRetrieve.c, que depende de la HAL vieja.
 *
 * tm151_raw_test pide los datos sin procesar (EP_CMD_Raw_GYRO_ACC_MAG_:
 * giroscopio, acelerometro y magnetometro) para saber si el giroscopio ve un
 * giro aunque el rumbo de la TM151 no cambie, y cuenta las tramas que la TM151
 * envia por su cuenta.
 */
#include "imu_tm151.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "EasyProfile.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TM151_UART UART_NUM_1
#define TM151_BAUD 115200 // los firmwares viejos piden 115600; la diferencia (0,35 %) no afecta

#define RAD_A_GRADOS 57.29578f
#define CMD_NINGUNA 0x7F // cmd de un encabezado lleno de unos: ninguna trama completa

static int abrir_uart(int tx_gpio, int rx_gpio)
{
    static bool protocol_ready = false;
    if (!protocol_ready) {
        EasyProfile_C_Interface_Init(); // reserva memoria: solo una vez
        protocol_ready = true;
    }

    uart_config_t ucfg = {
        .baud_rate = TM151_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(TM151_UART, 2048, 0, 0, NULL, 0) != ESP_OK) {
        printf("ERROR: no se pudo abrir la UART de la IMU.\n");
        return 1;
    }
    if (uart_param_config(TM151_UART, &ucfg) != ESP_OK ||
        uart_set_pin(TM151_UART, tx_gpio, rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        printf("ERROR: no se pudo configurar la UART de la IMU.\n");
        uart_driver_delete(TM151_UART);
        return 1;
    }
    return 0;
}

int tm151_test(int tx_gpio, int rx_gpio, int secs, bool (*stop_requested)(void))
{
    if (abrir_uart(tx_gpio, rx_gpio) != 0) {
        return 1;
    }

    printf("Pidiendo los angulos a la TM151 10 veces por segundo durante %d s\n", secs);
    printf("(ESP32 TX GPIO%d -> IMU, IMU -> ESP32 RX GPIO%d). Gira el robot con la mano.\n", tx_gpio, rx_gpio);
    printf("Presiona Enter para terminar.\n");

    long bytes = 0;
    int answers = 0;
    uint8_t buf[128];
    for (int k = 0; k < secs * 10; k++) {
        char *tx = NULL;
        int ntx = 0;
        if (EasyProfile_C_Interface_TX_Request(EP_ID_BROADCAST_, EP_CMD_RPY_, &tx, &ntx) == EP_SUCC_) {
            uart_write_bytes(TM151_UART, tx, ntx);
        }
        int n = uart_read_bytes(TM151_UART, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (n > 0) {
            bytes += n;
            Ep_Header header;
            if (EasyProfile_C_Interface_RX((char *)buf, n, &header) == EP_SUCC_ && header.cmd == EP_CMD_RPY_) {
                answers++;
                if (answers % 2 == 1) { // unas 5 lineas por segundo
                    printf("alabeo %7.1f  cabeceo %7.1f  rumbo %7.1f\n",
                           (double)ep_RPY.roll, (double)ep_RPY.pitch, (double)ep_RPY.yaw);
                }
            }
        }
        if (stop_requested()) {
            break;
        }
    }
    uart_driver_delete(TM151_UART);

    printf("\nBytes recibidos: %ld. Respuestas de angulos validas: %d.\n", bytes, answers);
    if (answers > 0) {
        printf("La TM151 responde y entrega angulos: funciona.\n");
    } else if (bytes > 0) {
        printf("Llegan datos pero no respuestas validas: revisa la velocidad (baudios) configurada en la IMU.\n");
    } else {
        printf("La IMU no respondio. Revisa su alimentacion y que TX/RX no esten cruzados al reves.\n");
    }
    return 0;
}

/* ------------------------------------------------------------ datos crudos */

typedef struct {
    unsigned crudas, rpy, combo, estado, ack, otras;
} conteo_t;

static void contar(conteo_t *c, unsigned cmd)
{
    switch (cmd) {
    case EP_CMD_Raw_GYRO_ACC_MAG_: c->crudas++; break;
    case EP_CMD_RPY_: c->rpy++; break;
    case EP_CMD_COMBO_: c->combo++; break;
    case EP_CMD_STATUS_: c->estado++; break;
    case EP_CMD_ACK_: c->ack++; break;
    default: c->otras++; break;
    }
}

int tm151_raw_test(int tx_gpio, int rx_gpio, int secs, bool listen_only, bool (*stop_requested)(void))
{
    if (abrir_uart(tx_gpio, rx_gpio) != 0) {
        return 1;
    }

    if (listen_only) {
        printf("Escuchando a la TM151 durante %d s, sin enviarle nada.\n", secs);
    } else {
        printf("Pidiendo los datos crudos a la TM151 10 veces por segundo durante %d s.\n", secs);
    }
    printf("Deja el robot quieto 3 s, gira el soporte 90 grados despacio y dejalo quieto. Enter para terminar.\n");
    printf("gz: giro que mide el giroscopio (grados/s). acum: su integral, sin el sesgo medido con el robot quieto.\n");
    printf("mag: campo magnetico (1 = campo de la Tierra) y su angulo en el plano x-y.\n");

    conteo_t c = {0};
    long bytes = 0;
    int pedidos = 0;
    unsigned malas = 0; // tramas completas de un tipo conocido con un largo que no corresponde

    /* Giroscopio z: integral (trapecios) con el reloj de la IMU. El sesgo se
       estima con las muestras de robot quieto (|gz| < 1 grado/s) y se descuenta.
       Una respuesta a un pedido puede repetir la ultima muestra que la TM151
       envio sola (misma marca de tiempo): esa no se integra otra vez. */
    bool hay_cruda = false;
    float gz_ant = 0.0f;
    uint32_t t_ant = 0;
    int64_t host_ant = 0;
    double acum_bruto = 0.0, tiempo_integ = 0.0, suma_sesgo = 0.0;
    int n_sesgo = 0;
    unsigned repetidas = 0;
    float gz = 0.0f, gz_max = 0.0f;

    /* Magnetometro: vector medio del primer segundo y media movil al final. */
    double mx0 = 0.0, my0 = 0.0;
    int n_mag0 = 0;
    float mxf = 0.0f, myf = 0.0f, mx = 0.0f, my = 0.0f, mz = 0.0f, mod = 0.0f;
    float mod_min = 1e9f, mod_max = 0.0f, acc_mod = 0.0f;

    bool hay_rpy = false;
    float yaw = 0.0f, roll = 0.0f, pitch = 0.0f;

    const int64_t t0 = esp_timer_get_time();
    const int64_t fin = t0 + (int64_t)secs * 1000000;
    int64_t proximo_pedido = t0;
    int64_t proxima_linea = t0 + 200000;
    uint8_t buf[64];

    while (esp_timer_get_time() < fin) {
        if (!listen_only && esp_timer_get_time() >= proximo_pedido) {
            char *tx = NULL;
            int ntx = 0;
            if (EasyProfile_C_Interface_TX_Request(EP_ID_BROADCAST_, EP_CMD_Raw_GYRO_ACC_MAG_, &tx, &ntx) == EP_SUCC_) {
                uart_write_bytes(TM151_UART, tx, ntx);
                pedidos++;
            }
            proximo_pedido += 100000;
        }

        int n = uart_read_bytes(TM151_UART, buf, sizeof(buf), pdMS_TO_TICKS(10));
        for (int i = 0; i < n; i++) {
            /* Byte a byte: la biblioteca arma una trama por llamada y deja el
               resto en su cola, que solo se vacia si le llegan mas bytes. */
            Ep_Header h;
            memset(&h, 0xFF, sizeof(h));
            int r = EasyProfile_C_Interface_RX((char *)&buf[i], 1, &h);
            if (h.cmd == CMD_NINGUNA) {
                continue; // la trama sigue incompleta
            }
            contar(&c, h.cmd);
            if (r != EP_SUCC_) {
                if (h.cmd == EP_CMD_Raw_GYRO_ACC_MAG_ || h.cmd == EP_CMD_RPY_) {
                    malas++;
                }
                continue;
            }
            const int64_t ahora = esp_timer_get_time();
            if (h.cmd == EP_CMD_RPY_) {
                hay_rpy = true;
                yaw = ep_RPY.yaw;
                roll = ep_RPY.roll;
                pitch = ep_RPY.pitch;
            } else if (h.cmd == EP_CMD_Raw_GYRO_ACC_MAG_) {
                gz = ep_Raw_GyroAccMag.gyro[2] * RAD_A_GRADOS;
                const uint32_t t = ep_Raw_GyroAccMag.timeStamp;
                if (hay_cruda && t == t_ant) {
                    repetidas++; // la misma muestra otra vez
                    continue;
                }
                if (hay_cruda) {
                    double dt = (double)(uint32_t)(t - t_ant) * 1e-6; // reloj de la IMU
                    if (dt > 0.5) {
                        dt = (double)(ahora - host_ant) * 1e-6; // si su reloj no sirve, el del ESP32
                    }
                    if (dt > 0.0 && dt <= 0.5) {
                        acum_bruto += 0.5 * (double)(gz + gz_ant) * dt;
                        tiempo_integ += dt;
                    }
                }
                hay_cruda = true;
                gz_ant = gz;
                t_ant = t;
                host_ant = ahora;
                if (fabsf(gz) < 1.0f) {
                    suma_sesgo += gz;
                    n_sesgo++;
                }
                if (fabsf(gz) > gz_max) {
                    gz_max = fabsf(gz);
                }

                mx = ep_Raw_GyroAccMag.mag[0];
                my = ep_Raw_GyroAccMag.mag[1];
                mz = ep_Raw_GyroAccMag.mag[2];
                mod = sqrtf(mx * mx + my * my + mz * mz);
                mod_min = fminf(mod_min, mod);
                mod_max = fmaxf(mod_max, mod);
                if (ahora - t0 < 1000000) {
                    mx0 += mx;
                    my0 += my;
                    n_mag0++;
                    mxf = mx;
                    myf = my;
                } else {
                    mxf = 0.8f * mxf + 0.2f * mx;
                    myf = 0.8f * myf + 0.2f * my;
                }
                const float ax = ep_Raw_GyroAccMag.acc[0], ay = ep_Raw_GyroAccMag.acc[1];
                const float az = ep_Raw_GyroAccMag.acc[2];
                acc_mod = sqrtf(ax * ax + ay * ay + az * az);
            }
        }
        if (n > 0) {
            bytes += n;
        }

        if (esp_timer_get_time() >= proxima_linea) {
            proxima_linea += 200000;
            const double sesgo = n_sesgo > 0 ? suma_sesgo / n_sesgo : 0.0;
            if (hay_cruda) {
                printf("gz %+7.1f gr/s  acum %+7.1f gr | mag %+5.2f %+5.2f %+5.2f (ang %+6.1f, mod %4.2f) | acc %4.2f g",
                       (double)gz, acum_bruto - sesgo * tiempo_integ, (double)mx, (double)my, (double)mz,
                       (double)(atan2f(my, mx) * RAD_A_GRADOS), (double)mod, (double)acc_mod);
                if (hay_rpy) {
                    printf(" | rumbo %6.1f", (double)yaw);
                }
                printf("\n");
            } else if (hay_rpy) {
                printf("(sin tramas crudas) rumbo %6.1f  alabeo %6.1f  cabeceo %6.1f\n",
                       (double)yaw, (double)roll, (double)pitch);
            }
        }
        if (stop_requested()) {
            break;
        }
    }
    uart_driver_delete(TM151_UART);

    const double dur = (double)(esp_timer_get_time() - t0) * 1e-6;
    const unsigned total = c.crudas + c.rpy + c.combo + c.estado + c.ack + c.otras;
    printf("\nResumen de %.1f s: %ld bytes recibidos", dur, bytes);
    if (!listen_only) {
        printf("; %d pedidos de datos crudos", pedidos);
    }
    printf(".\nTramas completas: %u (%.1f por segundo): crudas %u, angulos (RPY) %u, combinadas %u, estado %u, "
           "confirmaciones %u, otras %u; de largo incorrecto %u.\n",
           total, dur > 0.0 ? total / dur : 0.0, c.crudas, c.rpy, c.combo, c.estado, c.ack, c.otras, malas);
    if (!hay_cruda) {
        printf("No llego ninguna trama cruda valida: no hay datos del giroscopio.\n");
        if (listen_only) {
            printf("La TM151 no envia datos crudos por su cuenta; prueba sin 'escuchar' para pedirlos.\n");
        }
        return 0;
    }
    const double sesgo = n_sesgo > 0 ? suma_sesgo / n_sesgo : 0.0;
    const double ang0 = n_mag0 > 0 ? atan2(my0 / n_mag0, mx0 / n_mag0) * RAD_A_GRADOS : 0.0;
    const double angf = atan2((double)myf, (double)mxf) * RAD_A_GRADOS;
    double cambio_mag = angf - ang0;
    while (cambio_mag > 180.0) {
        cambio_mag -= 360.0;
    }
    while (cambio_mag < -180.0) {
        cambio_mag += 360.0;
    }
    printf("Giroscopio z: sesgo %+.2f gr/s (%d muestras con el robot quieto); maximo %.1f gr/s; "
           "GIRO ACUMULADO %+.1f gr; muestras repetidas %u.\n",
           sesgo, n_sesgo, (double)gz_max, acum_bruto - sesgo * tiempo_integ, repetidas);
    printf("Magnetometro: angulo al empezar %+.1f y al terminar %+.1f (cambio %+.1f gr); modulo de %.2f a %.2f.\n",
           ang0, angf, cambio_mag, (double)mod_min, (double)mod_max);
    printf("Acelerometro: modulo %.2f g (quieto debe dar cerca de 1).\n", (double)acc_mod);
    printf("Como leerlo, si se giro el soporte 90 grados:\n");
    printf("  - GIRO ACUMULADO cerca de 90 (o -90): el giroscopio funciona; el rumbo fijo lo pone el filtro de la TM151.\n");
    printf("  - GIRO ACUMULADO cerca de 0: el giroscopio z no ve el giro.\n");
    printf("  - Angulo del magnetometro casi sin cambio, o modulo lejos de 1: el campo del robot (imanes) domina.\n");
    return 0;
}
