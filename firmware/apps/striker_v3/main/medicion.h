/*
 * Striker v3 - medicion de tiempos sin instrumentos externos.
 *
 * Cada medidor guarda numero de muestras, minimo, maximo, suma e histograma
 * (casillas de 1 us). Tiene un solo escritor (una tarea o una ISR) y se lee
 * desde la consola con un seqlock, sin mutex: el escritor nunca se bloquea.
 * No usa float, porque tambien se llama desde ISR.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MED_CASILLAS 200 /* casillas (de 1 us si no se dice otra cosa); la ultima junta todo lo que se pasa */

typedef struct {
    const char *nombre;      /* nombre corto para la consola */
    const char *descripcion;
    uint32_t ticks_por_us;   /* 10 = gptimer, 240 = ciclos de CPU, 80 = captura, 1 = us */
    int32_t base_us;         /* valor (en us) de la casilla 0 */
    uint32_t ancho_us;       /* ancho de cada casilla en us (0 = 1 us) */
    volatile uint32_t seq;   /* seqlock: impar mientras el escritor actualiza */
    uint32_t gen;            /* generacion del ultimo "stats reset" aplicado */
    uint32_t n;
    uint32_t min;
    uint32_t max;
    uint64_t suma;
    uint32_t bajo;           /* muestras por debajo de base_us */
    uint32_t hist[MED_CASILLAS + 1];
} medidor_t;

#define MEDIDOR(nom, desc, tpu, base) \
    { .nombre = (nom), .descripcion = (desc), .ticks_por_us = (tpu), .base_us = (base) }
/* Con casillas de 'ancho' us (para medidas de varios ms, como la respuesta de
 * la IMU: con 50 us, las 200 casillas cubren 10 ms). */
#define MEDIDOR_ANCHO(nom, desc, tpu, base, ancho) \
    { .nombre = (nom), .descripcion = (desc), .ticks_por_us = (tpu), .base_us = (base), .ancho_us = (ancho) }
/* Ancho de casilla de un medidor, en us. */
static inline uint32_t med_ancho_us(const medidor_t *m)
{
    return m->ancho_us ? m->ancho_us : 1u;
}

/* Agrega una muestra (en ticks del medidor). Solo la llama su escritor. */
void med_registrar(medidor_t *m, uint32_t ticks);

/* Copia coherente para leer desde otra tarea (si no hay muestras desde el
 * ultimo reinicio, la copia queda con n = 0). */
void med_copiar(const medidor_t *m, medidor_t *copia);

/* Pide reiniciar todos los medidores: cada escritor borra los suyos en su
 * siguiente muestra. */
void med_reiniciar_todo(void);

/* Medidores de T_ctrl (los escribe T_ctrl) y de la captura MCPWM (los escribe
 * la ISR de la captura, en el Core 0). */
extern medidor_t g_med_lat_isr;
extern medidor_t g_med_activacion;
extern medidor_t g_med_periodo;
extern medidor_t g_med_duracion;
extern medidor_t g_med_cap_periodo;
extern medidor_t g_med_cap_ancho;
/* Medidores de T_imu (P4c; los escribe T_imu en imu.cpp). Casillas anchas:
 * la respuesta de la IMU tarda milisegundos. */
extern medidor_t g_med_imu_inicio; /* de la liberacion de T_imu al inicio de su trabajo */
extern medidor_t g_med_imu_resp;   /* del pedido a la respuesta completa (solo las validas) */
extern medidor_t g_med_imu_cpu;    /* CPU de cada transaccion, sin la espera */

/* Contadores de T_ctrl desde el arranque. */
extern volatile uint32_t g_activaciones;
extern volatile uint32_t g_perdidas;

/* Mascara del pin de medida que T_ctrl sube y baja (0 = apagado). */
extern volatile uint32_t g_pin_mascara;

/* Carga sintetica de T_ctrl, en ciclos de CPU (para validar las medidas). */
extern volatile uint32_t g_carga_ciclos;

/* Flancos que vio la captura desde que se activo el pin o desde el ultimo
 * "stats reset" (los escribe la ISR de la captura). Sirven para explicar una
 * captura sin datos: con un pulso mas corto que la latencia de la ISR (unos
 * pocos us) se pierde la subida o la bajada de cada pulso. */
extern volatile uint32_t g_cap_subidas;
extern volatile uint32_t g_cap_bajadas;
extern volatile uint32_t g_cap_bajadas_sin_subida;
extern volatile uint32_t g_cap_subidas_seguidas;
void med_cap_reiniciar_flancos(void);

/* Pin de medida con captura MCPWM: solo acepta pines libres en Striker 1
 * (GPIO 9 a 14). pin < 0 lo apaga. Devuelve false si el pin no esta
 * permitido, si se uso con medir_pulso (puede tener un puente a un pin de
 * motor) o si falla. */
bool med_pin_configurar(int pin);
int med_pin_actual(void);

/* Comando medir_pulso (P4a): captura MCPWM en un pin que solo es entrada,
 * para medir una senal externa traida con un cable puente (por ejemplo, la de
 * un ESC). Usa la captura del grupo 0, aparte del pin de medida. Los valores
 * van en ticks de la captura (80 por us). */
typedef struct {
    uint32_t subidas;
    uint32_t bajadas;
    uint32_t anchos;      /* pulsos completos (subida y bajada) */
    uint32_t ancho_min;
    uint32_t ancho_max;
    uint64_t ancho_suma;
    uint32_t periodos;    /* entre dos subidas seguidas */
    uint32_t periodo_min;
    uint32_t periodo_max;
    uint64_t periodo_suma;
} med_pulso_t;

#define MED_TICKS_POR_US 80u

/* Mide durante ms milisegundos (bloquea a quien llama). Acepta GPIO 9 a 14
 * salvo el pin de medida activo. Devuelve false si el pin no sirve o falla. */
bool med_pulso_medir(int pin, uint32_t ms, med_pulso_t *r);

#ifdef __cplusplus
}
#endif
