/*
 * Striker v3 - medicion de tiempos sin instrumentos externos.
 *
 * Medidores con un solo escritor y lectura por seqlock, y el pin de medida:
 * T_ctrl lo sube al empezar y lo baja al terminar, y un canal de captura del
 * MCPWM anota por hardware el instante de cada flanco (resolucion de 12,5 ns).
 * Asi se mide el periodo real y la duracion de T_ctrl sin analizador logico.
 */
#include <string.h>

#include "driver/gpio.h"
#include "driver/mcpwm_cap.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "medicion.h"

#define GRUPO_CAPTURA       1
#define GRUPO_CAPTURA_PULSO 0 /* medir_pulso: la otra captura, para no chocar con el pin de medida */
#define HZ_CAPTURA_ESPERADO 80000000u /* 80 ticks por us */

/* Pines que Striker 1 no usa y que no son de arranque, USB, flash, PSRAM ni
 * UART0. (En Striker 2, 9, 11, 12 y 13 estan ocupados.) En el robot,
 * confirmar antes que el pin elegido este libre. */
static const int PINES_PERMITIDOS[] = {9, 10, 11, 12, 13, 14};

/* Pines usados con medir_pulso desde el arranque: pueden tener un cable
 * puente a un pin de motor, asi que pin_medida no los convierte en salida. */
static uint32_t s_pines_con_puente;

static volatile uint32_t s_generacion = 1;

medidor_t g_med_lat_isr = MEDIDOR("lat_isr", "Latencia de la ISR del gptimer", 10, 0);
medidor_t g_med_activacion = MEDIDOR("activacion", "Retraso de T_ctrl frente al instante ideal (su variacion es el jitter)", 10, 0);
medidor_t g_med_periodo = MEDIDOR("periodo", "Periodo entre ISR del gptimer (contador de ciclos)", 240, 900);
medidor_t g_med_duracion = MEDIDOR("duracion", "Duracion del trabajo de T_ctrl (contador de ciclos)", 240, 0);
medidor_t g_med_cap_periodo = MEDIDOR("cap_periodo", "Periodo en el pin de medida (captura MCPWM)", 80, 900);
medidor_t g_med_cap_ancho = MEDIDOR("cap_ancho", "Ancho del pulso en el pin de medida (captura MCPWM)", 80, 0);
/* T_imu (P4c): inicio en casillas de 10 us (hasta 2 ms) y tiempo entre muestras en casillas de 100 us
 * (hasta 20 ms; la TM151 de Striker 1 envia una cada ~11 ms). */
medidor_t g_med_imu_inicio = MEDIDOR_ANCHO("imu_inicio", "T_imu: de su liberacion al inicio de su trabajo", 1, 0, 10);
medidor_t g_med_imu_dt =
    MEDIDOR_ANCHO("imu_dt", "TM151: entre dos muestras crudas (reloj de la IMU)", 1, 0, 100);
medidor_t g_med_imu_cpu =
    MEDIDOR("imu_cpu", "T_imu: CPU de cada ciclo (leer, decodificar e integrar; contador de ciclos)", 240, 0);

volatile uint32_t g_activaciones;
volatile uint32_t g_perdidas;
volatile uint32_t g_pin_mascara;
volatile uint32_t g_carga_ciclos;

volatile uint32_t g_cap_subidas;
volatile uint32_t g_cap_bajadas;
volatile uint32_t g_cap_bajadas_sin_subida;
volatile uint32_t g_cap_subidas_seguidas;

static mcpwm_cap_timer_handle_t s_cap_timer;
static mcpwm_cap_channel_handle_t s_cap_canal;
static int s_pin = -1;
static uint32_t s_cap_subida;
static bool s_cap_hay_subida;
static bool s_cap_ultimo_subida; /* el ultimo flanco visto fue de subida */

void IRAM_ATTR med_registrar(medidor_t *m, uint32_t ticks)
{
    uint32_t gen = s_generacion;
    m->seq++;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (m->gen != gen) {
        m->gen = gen;
        m->n = 0;
        m->min = UINT32_MAX;
        m->max = 0;
        m->suma = 0;
        m->bajo = 0;
        for (int i = 0; i <= MED_CASILLAS; i++) {
            m->hist[i] = 0;
        }
    }
    m->n++;
    m->suma += ticks;
    if (ticks < m->min) {
        m->min = ticks;
    }
    if (ticks > m->max) {
        m->max = ticks;
    }
    int32_t us = (int32_t)(ticks / m->ticks_por_us) - m->base_us;
    if (us < 0) {
        m->bajo++;
    } else {
        uint32_t casilla = (uint32_t)us;
        if (m->ancho_us > 1u) {
            casilla /= m->ancho_us; /* division entera por hardware: sigue en IRAM */
        }
        m->hist[(casilla < MED_CASILLAS) ? casilla : MED_CASILLAS]++;
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    m->seq++;
}

void med_copiar(const medidor_t *m, medidor_t *copia)
{
    uint32_t s1;
    uint32_t s2;
    do {
        s1 = m->seq;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        memcpy(copia, (const void *)m, sizeof(*copia));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        s2 = m->seq;
    } while (s1 != s2 || (s1 & 1u));

    if (copia->gen != s_generacion) {
        copia->n = 0;
        copia->min = 0;
        copia->max = 0;
        copia->suma = 0;
        copia->bajo = 0;
        memset(copia->hist, 0, sizeof(copia->hist));
    }
}

void med_reiniciar_todo(void)
{
    s_generacion++;
}

/* ISR de la captura (Core 0): flanco de subida = inicio de T_ctrl.
 * Si el pulso es mas corto que la latencia de esta interrupcion, la subida y
 * la bajada llegan juntas y solo se ve una: se cuentan esos casos para que la
 * consola lo explique en vez de decir "sin datos". */
static bool IRAM_ATTR al_capturar(mcpwm_cap_channel_handle_t canal, const mcpwm_capture_event_data_t *ev, void *ctx)
{
    (void)canal;
    (void)ctx;
    uint32_t valor = ev->cap_value;
    if (ev->cap_edge == MCPWM_CAP_EDGE_POS) {
        g_cap_subidas++;
        if (s_cap_hay_subida) {
            med_registrar(&g_med_cap_periodo, valor - s_cap_subida);
            if (s_cap_ultimo_subida) {
                g_cap_subidas_seguidas++; /* falto la bajada entre dos subidas */
            }
        }
        s_cap_subida = valor;
        s_cap_hay_subida = true;
        s_cap_ultimo_subida = true;
    } else {
        g_cap_bajadas++;
        if (s_cap_hay_subida && s_cap_ultimo_subida) {
            med_registrar(&g_med_cap_ancho, valor - s_cap_subida);
        } else {
            g_cap_bajadas_sin_subida++; /* falto la subida de este pulso */
        }
        s_cap_ultimo_subida = false;
    }
    return false;
}

void med_cap_reiniciar_flancos(void)
{
    g_cap_subidas = 0;
    g_cap_bajadas = 0;
    g_cap_bajadas_sin_subida = 0;
    g_cap_subidas_seguidas = 0;
}

static void captura_apagar(void)
{
    g_pin_mascara = 0;
    vTaskDelay(pdMS_TO_TICKS(5)); /* T_ctrl deja de mover el pin */
    if (s_cap_timer) {
        mcpwm_capture_timer_stop(s_cap_timer);
    }
    if (s_cap_canal) {
        mcpwm_capture_channel_disable(s_cap_canal);
        mcpwm_del_capture_channel(s_cap_canal);
        s_cap_canal = NULL;
    }
    if (s_cap_timer) {
        mcpwm_capture_timer_disable(s_cap_timer);
        mcpwm_del_capture_timer(s_cap_timer);
        s_cap_timer = NULL;
    }
    if (s_pin >= 0) {
        gpio_reset_pin(s_pin);
        s_pin = -1;
    }
    s_cap_hay_subida = false;
    s_cap_ultimo_subida = false;
    med_cap_reiniciar_flancos();
}

static bool pin_permitido(int pin)
{
    for (size_t i = 0; i < sizeof(PINES_PERMITIDOS) / sizeof(PINES_PERMITIDOS[0]); i++) {
        if (PINES_PERMITIDOS[i] == pin) {
            return true;
        }
    }
    return false;
}

bool med_pin_configurar(int pin)
{
    if (pin < 0) {
        captura_apagar();
        return true;
    }
    if (!pin_permitido(pin) || (s_pines_con_puente & (1u << pin)) != 0) {
        return false;
    }

    captura_apagar();
    s_pin = pin; /* desde aqui, captura_apagar() lo deja como estaba */

    mcpwm_capture_timer_config_t cfg_timer = {
        .group_id = GRUPO_CAPTURA,
        .clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT,
    };
    mcpwm_capture_channel_config_t cfg_canal = {
        .gpio_num = pin,
        .prescale = 1,
        .flags.pos_edge = true,
        .flags.neg_edge = true,
    };
    mcpwm_capture_event_callbacks_t callbacks = {.on_cap = al_capturar};
    uint32_t resolucion = 0;

    if (mcpwm_new_capture_timer(&cfg_timer, &s_cap_timer) != ESP_OK ||
        mcpwm_capture_timer_get_resolution(s_cap_timer, &resolucion) != ESP_OK ||
        resolucion != HZ_CAPTURA_ESPERADO ||
        mcpwm_new_capture_channel(s_cap_timer, &cfg_canal, &s_cap_canal) != ESP_OK ||
        mcpwm_capture_channel_register_event_callbacks(s_cap_canal, &callbacks, NULL) != ESP_OK ||
        mcpwm_capture_channel_enable(s_cap_canal) != ESP_OK) {
        captura_apagar();
        return false;
    }
    /* La captura deja el pin como entrada. Se habilita tambien la salida (GPIO
     * simple) para que T_ctrl lo mueva y la captura lea ese mismo pin. */
    gpio_set_level(pin, 0);
    if (gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT) != ESP_OK ||
        mcpwm_capture_timer_enable(s_cap_timer) != ESP_OK ||
        mcpwm_capture_timer_start(s_cap_timer) != ESP_OK) {
        captura_apagar();
        return false;
    }
    g_pin_mascara = 1u << pin;
    return true;
}

int med_pin_actual(void)
{
    return s_pin;
}

/* ---------------------------------------------------------------------- */
/* medir_pulso: senal externa en un pin que solo es entrada                */
/* ---------------------------------------------------------------------- */

static med_pulso_t s_pulso;        /* lo escribe la ISR de esta captura (Core 0) */
static uint32_t s_pulso_subida;
static bool s_pulso_hay_subida;
static bool s_pulso_ultimo_subida;

static bool IRAM_ATTR al_capturar_pulso(mcpwm_cap_channel_handle_t canal, const mcpwm_capture_event_data_t *ev,
                                        void *ctx)
{
    (void)canal;
    (void)ctx;
    uint32_t valor = ev->cap_value;
    med_pulso_t *r = &s_pulso;
    if (ev->cap_edge == MCPWM_CAP_EDGE_POS) {
        r->subidas++;
        if (s_pulso_hay_subida) {
            uint32_t p = valor - s_pulso_subida;
            r->periodos++;
            r->periodo_suma += p;
            if (p < r->periodo_min) {
                r->periodo_min = p;
            }
            if (p > r->periodo_max) {
                r->periodo_max = p;
            }
        }
        s_pulso_subida = valor;
        s_pulso_hay_subida = true;
        s_pulso_ultimo_subida = true;
    } else {
        r->bajadas++;
        if (s_pulso_hay_subida && s_pulso_ultimo_subida) {
            uint32_t a = valor - s_pulso_subida;
            r->anchos++;
            r->ancho_suma += a;
            if (a < r->ancho_min) {
                r->ancho_min = a;
            }
            if (a > r->ancho_max) {
                r->ancho_max = a;
            }
        }
        s_pulso_ultimo_subida = false;
    }
    return false;
}

bool med_pulso_medir(int pin, uint32_t ms, med_pulso_t *r)
{
    if (!pin_permitido(pin) || pin == s_pin) {
        return false;
    }
    /* Desde aqui el pin puede tener un puente a un pin de motor: pin_medida
     * ya no lo acepta hasta reiniciar la placa. */
    s_pines_con_puente |= 1u << pin;

    memset(&s_pulso, 0, sizeof(s_pulso));
    s_pulso.ancho_min = UINT32_MAX;
    s_pulso.periodo_min = UINT32_MAX;
    s_pulso_hay_subida = false;
    s_pulso_ultimo_subida = false;

    mcpwm_cap_timer_handle_t timer = NULL;
    mcpwm_cap_channel_handle_t canal = NULL;
    mcpwm_capture_timer_config_t cfg_timer = {
        .group_id = GRUPO_CAPTURA_PULSO,
        .clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT,
    };
    /* Solo entrada (nunca salida). */
    mcpwm_capture_channel_config_t cfg_canal = {
        .gpio_num = pin,
        .prescale = 1,
        .flags.pos_edge = true,
        .flags.neg_edge = true,
    };
    mcpwm_capture_event_callbacks_t callbacks = {.on_cap = al_capturar_pulso};
    uint32_t resolucion = 0;
    bool ok = mcpwm_new_capture_timer(&cfg_timer, &timer) == ESP_OK &&
              mcpwm_capture_timer_get_resolution(timer, &resolucion) == ESP_OK &&
              resolucion == HZ_CAPTURA_ESPERADO && mcpwm_new_capture_channel(timer, &cfg_canal, &canal) == ESP_OK &&
              /* Pull-down: sin puente, el pin queda en bajo y no aparecen pulsos
               * falsos; con el puente, la salida del otro pin manda. (Se pone
               * aparte porque los flags de pull de la captura cambian entre
               * versiones de ESP-IDF.) */
              gpio_pullup_dis(pin) == ESP_OK && gpio_pulldown_en(pin) == ESP_OK &&
              mcpwm_capture_channel_register_event_callbacks(canal, &callbacks, NULL) == ESP_OK &&
              mcpwm_capture_channel_enable(canal) == ESP_OK && mcpwm_capture_timer_enable(timer) == ESP_OK &&
              mcpwm_capture_timer_start(timer) == ESP_OK;
    if (ok) {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
    if (timer) {
        mcpwm_capture_timer_stop(timer);
    }
    if (canal) {
        mcpwm_capture_channel_disable(canal); /* desde aqui la ISR ya no escribe */
        mcpwm_del_capture_channel(canal);
    }
    if (timer) {
        mcpwm_capture_timer_disable(timer);
        mcpwm_del_capture_timer(timer);
    }
    gpio_reset_pin(pin); /* entrada otra vez, como al arrancar */
    if (ok) {
        *r = s_pulso;
    }
    return ok;
}
