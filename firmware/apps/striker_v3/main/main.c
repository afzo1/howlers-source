/*
 * Striker v3 - firmware unificado para Striker 1 y Striker 2 (ESP32-S3).
 *
 * Estado actual (P4c): todas las tareas de la Entrega 1, el lazo de 1 kHz
 * despertado por el gptimer, la medicion de tiempos, las primitivas entre
 * tareas, la maquina de modos, el enlace WiFi con latido, el driver de los
 * ESC, los encoders leidos por el ULP-RISC-V, que ademas vigila el lazo, y la
 * IMU TM151 por UART. Los pines de motor, el ADC y la UART de la IMU solo se
 * configuran si se elige un robot en menuconfig (por defecto, ninguno); los
 * ESC arrancan con pulsos de parada.
 * Un motor solo se mueve con el comando "motor", en modo calibracion, con
 * limite de potencia y de tiempo. Teleop, Ruta y Autotune no mueven nada.
 */
#include <stdio.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "almacen.h"
#include "consola.h"
#include "encoders.h"
#include "imu.h"
#include "motores.h"
#include "nav.h"
#include "tareas.h"

/* NVS por defecto: la usa el WiFi para su calibracion de radio. Si la
 * particion viene de otro firmware o de otra version, se borra y se vuelve a
 * crear (solo la particion "nvs", nunca "nvs_striker"). */
static void iniciar_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        printf("NVS: la particion 'nvs' venia de otro firmware; se borra y se crea de nuevo.\n");
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    if (err != ESP_OK) {
        printf("NVS: no se pudo iniciar (%s). El WiFi puede fallar.\n", esp_err_to_name(err));
    }
}

void app_main(void)
{
    printf("\nStriker v3 (P6b: navegacion). Robot de menuconfig: %s.\n", motores_robot_nombre());
    /* Driver de la consola (UART0) antes de que otra tarea imprima. */
    consola_preparar();
    iniciar_nvs();
    almacen_iniciar(); /* P5b: "nvs_striker", para las ganancias */
    /* Pila de red y bucle de eventos: antes de las tareas que abren sockets. */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    /* ULP y ADC1 desde el Core 0, antes de las tareas: su interrupcion queda
     * en este nucleo. T_supervisor revisa el resultado en Boot. */
    encoders_iniciar();
    /* UART de la IMU, tambien desde el Core 0: su interrupcion no retrasa la
     * activacion de T_ctrl en el Core 1. T_supervisor informa el resultado. */
    imu_iniciar();
    nav_iniciar(); /* P6b: geometria, limites y registro de rutas en la PSRAM */
    tareas_crear();
    printf("Escriba 'help' para ver los comandos.\n");
    consola_iniciar();
}
