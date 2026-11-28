/*
 * Striker v3 - firmware unificado para Striker 1 y Striker 2 (ESP32-S3).
 *
 * Estado actual (P3b): todas las tareas de la Entrega 1, el lazo de 1 kHz
 * despertado por el gptimer, la medicion de tiempos, las primitivas entre
 * tareas, la maquina de modos y el enlace WiFi con latido. No configura
 * ningun pin de motor: nada se mueve, aunque el modo diga teleop o ruta.
 */
#include <stdio.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "consola.h"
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
    printf("\nStriker v3 (P3b: modos y enlace WiFi). Ningun pin de motor configurado.\n");
    iniciar_nvs();
    /* Pila de red y bucle de eventos: antes de las tareas que abren sockets. */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    tareas_crear();
    printf("Escriba 'help' para ver los comandos.\n");
    consola_iniciar();
}
