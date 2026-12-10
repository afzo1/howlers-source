/*
 * Striker v3 - consola de depuracion por UART0.
 */
#pragma once

/* Antes de crear las tareas: driver de la UART0 y comandos. */
void consola_preparar(void);
/* Al final de app_main: arranca la tarea de la consola. */
void consola_iniciar(void);
