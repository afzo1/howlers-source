#pragma once

#include <stdbool.h>

/**
 * Pide los angulos a la IMU TM151 (Striker 1) durante secs segundos y los imprime.
 * stop_requested() se consulta en cada ciclo para terminar antes.
 * Devuelve 0 si la prueba se pudo ejecutar (aunque la IMU no responda).
 */
int tm151_test(int tx_gpio, int rx_gpio, int secs, bool (*stop_requested)(void));

/**
 * Pide a la TM151 los datos sin procesar (giroscopio, acelerometro y
 * magnetometro) 10 veces por segundo, o solo escucha si listen_only, durante
 * secs segundos. Imprime el giro del eje z y su integral, el campo magnetico y
 * cuantas tramas de cada tipo llegaron (tambien las que la TM151 envia sola).
 * Devuelve 0 si la prueba se pudo ejecutar.
 */
int tm151_raw_test(int tx_gpio, int rx_gpio, int secs, bool listen_only, bool (*stop_requested)(void));
