/*
 * striker_hal - encoders leidos por el ULP-RISC-V y vigilante del lazo (P4b).
 * Ver striker_hal/ulp_encoders.h y docs/striker_v3/04_memoria_ulp.md, 4.8.
 *
 * Lo que usa T_ctrl (ulp_enc_leer, ulp_enc_mv, ulp_enc_us, ulp_enc_latido)
 * esta en IRAM y solo toca la memoria RTC lenta y datos en DRAM.
 */
#include "striker_hal/ulp_encoders.h"

#include <string.h>

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_private/adc_share_hw_ctrl.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "ulp_common.h"
#include "ulp_main.h" /* variables del ULP (lo genera ESP-IDF al compilar ulp/ulp_main.c) */
#include "ulp_riscv.h"

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");

#define VIG_MAGIA      0x56494731u /* igual que en ulp/ulp_main.c */
#define MHZ_NOMINAL    17.5f       /* reloj RC del ULP del ESP32-S3 (ulp_riscv_utils.h) */
#define TABLA_PASO     64          /* cuentas del ADC entre dos puntos de la tabla */
#define TABLA_N        (4096 / TABLA_PASO + 1)
#define CAL_MIN_US     100000      /* ventana minima para calibrar el reloj del ULP */
#define RONDA_LARGA_US 500         /* si las 3 conversiones no caben en 250 us */
/* Si la lectura choca con la escritura del ULP (unos us), se insiste hasta 20 us. */
#define ESPERA_LECTURA_CICLOS (20u * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ)

/* Variables del ULP: siempre se leen y escriben como volatile de 32 bits. */
#define ULP(v)       (*(volatile uint32_t *)&ulp_##v)
#define ULP_ARR(v, i) (((volatile uint32_t *)&ulp_##v)[i])

static DRAM_ATTR uint16_t s_tabla[ULP_ENC_N][TABLA_N]; /* mV en 0, 64, 128, ... 4095 */
static adc_oneshot_unit_handle_t s_adc;
static ulp_enc_cfg_t s_cfg;
static bool s_listo;
static bool s_calibrado;
static float s_mhz = MHZ_NOMINAL;
static DRAM_ATTR volatile float s_us_por_ciclo = 1.0f / MHZ_NOMINAL;
static DRAM_ATTR volatile uint32_t s_reintentos;
static DRAM_ATTR volatile uint32_t s_fallidas;
static uint32_t s_cal_ccount;
static int64_t s_cal_t_us;
static bool s_cal_hay;
static void (*volatile s_al_aviso)(void);
static void (*volatile s_al_error)(void);

/* ---------------------------------------------------------------------- */

static uint32_t ciclos_para(uint32_t us, float mhz)
{
    return (uint32_t)((float)us * mhz + 0.5f);
}

/* Limites del vigilante en rondas, segun el periodo de la ronda. */
static void fijar_limites(void)
{
    uint32_t aviso = (s_cfg.aviso_ms * 1000u + s_cfg.ronda_us - 1) / s_cfg.ronda_us;
    uint32_t reinicio = (s_cfg.reinicio_ms * 1000u + s_cfg.ronda_us - 1) / s_cfg.ronda_us;
    ULP(limite_aviso) = aviso;
    ULP(limite_reinicio) = reinicio;
}

static esp_err_t tomar_adc(void)
{
    adc_oneshot_unit_init_cfg_t ucfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_RISCV,
    };
    esp_err_t err = adc_oneshot_new_unit(&ucfg, &s_adc);
    if (err != ESP_OK) {
        return err;
    }
    adc_oneshot_chan_cfg_t ccfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    for (int i = 0; i < ULP_ENC_N; i++) {
        err = adc_oneshot_config_channel(s_adc, (adc_channel_t)s_cfg.canal[i], &ccfg);
        if (err != ESP_OK) {
            return err;
        }
    }
    /* Lo mismo que hace ulp_adc_init() (ulp_adc.c) para su unico canal. */
    adc_set_hw_calibration_code(ADC_UNIT_1, ADC_ATTEN_DB_12);
    return ESP_OK;
}

/* Tabla crudo -> mV de cada canal con la calibracion de fabrica (eFuse). Se
 * arma una vez: adc_cali_raw_to_voltage esta en flash y T_ctrl no la puede
 * llamar. Sin calibracion de fabrica, una recta aproximada. */
static void armar_tablas(void)
{
    for (int i = 0; i < ULP_ENC_N; i++) {
        adc_cali_handle_t h = NULL;
        adc_cali_curve_fitting_config_t cc = {
            .unit_id = ADC_UNIT_1,
            .chan = (adc_channel_t)s_cfg.canal[i],
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        bool con_cal = adc_cali_create_scheme_curve_fitting(&cc, &h) == ESP_OK;
        for (int k = 0; k < TABLA_N; k++) {
            int crudo = k * TABLA_PASO;
            if (crudo > 4095) {
                crudo = 4095;
            }
            int mv = crudo * 3100 / 4095;
            if (con_cal && adc_cali_raw_to_voltage(h, crudo, &mv) != ESP_OK) {
                mv = crudo * 3100 / 4095;
            }
            s_tabla[i][k] = (uint16_t)(mv < 0 ? 0 : mv);
        }
        if (con_cal) {
            adc_cali_delete_scheme_curve_fitting(h);
        }
    }
}

esp_err_t ulp_enc_iniciar(const ulp_enc_cfg_t *cfg, ulp_enc_previo_t *previo)
{
    if (cfg == NULL || cfg->ronda_us < 100 || cfg->ronda_us > 1000 || cfg->aviso_ms == 0 || cfg->reinicio_ms == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    s_cfg = *cfg;

    /* 1. Un reinicio por software (como el que hace el vigilante) no reinicia
     * el ULP: detenerlo antes de tocar el ADC o su memoria, y copiar lo que
     * dejo el vigilante antes de que la carga del programa lo borre. */
    ulp_riscv_timer_stop();
    ulp_riscv_halt();
    esp_rom_delay_us(50);
    if (previo != NULL) {
        memset(previo, 0, sizeof(*previo));
        /* Al encender, la memoria RTC trae basura: la marca solo vale tras un
         * reinicio por software (el que hace el vigilante). */
        if (ULP(vig_magia) == VIG_MAGIA && esp_rom_get_reset_reason(0) == RESET_REASON_CORE_SW) {
            uint32_t lim = ULP(limite_aviso);
            previo->reinicio_por_vigilante = true;
            previo->rondas_aviso = ULP(vig_rondas_aviso);
            previo->rondas_reinicio = ULP(vig_rondas_reinicio);
            previo->ronda_us = (lim > 0) ? (s_cfg.aviso_ms * 1000u + lim / 2) / lim : s_cfg.ronda_us;
        }
    }

    /* 2. ADC1 en modo ULP, con los 3 canales, y la tabla crudo -> mV. */
    esp_err_t err = tomar_adc();
    if (err != ESP_OK) {
        return err;
    }
    armar_tablas();

    /* 3. Cargar el programa (borra toda la memoria reservada del ULP), poner
     * la configuracion y arrancarlo. Su main() no termina nunca. */
    err = ulp_riscv_load_binary(ulp_main_bin_start, (size_t)(ulp_main_bin_end - ulp_main_bin_start));
    if (err != ESP_OK) {
        return err;
    }
    for (int i = 0; i < ULP_ENC_N; i++) {
        ULP_ARR(canal, i) = s_cfg.canal[i];
    }
    ULP(ciclos_ronda) = ciclos_para(s_cfg.ronda_us, MHZ_NOMINAL);
    fijar_limites();
    ulp_set_wakeup_period(0, 1000); /* primer arranque al cabo de 1 ms */
    err = ulp_riscv_run();
    if (err != ESP_OK) {
        return err;
    }
    s_listo = true;
    return ESP_OK;
}

bool ulp_enc_listo(void)
{
    return s_listo;
}

static void IRAM_ATTR isr_aviso(void *arg)
{
    (void)arg;
    void (*f)(void) = s_al_aviso;
    if (f != NULL) {
        f();
    }
}

static void IRAM_ATTR isr_error(void *arg)
{
    (void)arg;
    void (*f)(void) = s_al_error;
    if (f != NULL) {
        f();
    }
}

esp_err_t ulp_enc_registrar_avisos(void (*al_aviso)(void), void (*al_error)(void))
{
    s_al_aviso = al_aviso;
    s_al_error = al_error;
    esp_err_t err = ulp_riscv_isr_register(isr_aviso, NULL, ULP_RISCV_SW_INT);
    if (err == ESP_OK) {
        err = ulp_riscv_isr_register(isr_error, NULL, ULP_RISCV_TRAP_INT);
    }
    return err;
}

bool IRAM_ATTR ulp_enc_leer(ulp_enc_muestra_t *m)
{
    /* El ULP escribe una ronda en unos pocos us cada 250 us. Si la lectura cae
     * en ese momento, se repite hasta que el ULP termine (como mucho 20 us). */
    uint32_t t0 = esp_cpu_get_cycle_count();
    for (;;) {
        uint32_t s1 = ULP(secuencia);
        if ((s1 & 1u) == 0) {
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            uint32_t r0 = ULP_ARR(crudo, 0);
            uint32_t r1 = ULP_ARR(crudo, 1);
            uint32_t r2 = ULP_ARR(crudo, 2);
            uint32_t inv = ULP(invalidos);
            uint32_t cc = ULP(ccount);
            uint32_t ro = ULP(ronda);
            __atomic_thread_fence(__ATOMIC_SEQ_CST);
            if (ULP(secuencia) == s1) {
                m->ronda = ro;
                m->ccount = cc;
                m->crudo[0] = (uint16_t)r0;
                m->crudo[1] = (uint16_t)r1;
                m->crudo[2] = (uint16_t)r2;
                m->invalidos = (uint16_t)inv;
                return true;
            }
        }
        s_reintentos = s_reintentos + 1;
        if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > ESPERA_LECTURA_CICLOS) {
            s_fallidas = s_fallidas + 1;
            return false;
        }
    }
}

uint32_t IRAM_ATTR ulp_enc_ronda(void)
{
    return ULP(ronda); /* una palabra de 32 bits: se lee entera aunque el ULP escriba */
}

uint16_t IRAM_ATTR ulp_enc_mv(int i, uint16_t crudo)
{
    if (i < 0 || i >= ULP_ENC_N) {
        return 0;
    }
    if (crudo > 4095) {
        crudo = 4095;
    }
    uint32_t k = crudo / TABLA_PASO;
    int32_t f = (int32_t)(crudo % TABLA_PASO);
    int32_t a = s_tabla[i][k];
    int32_t b = s_tabla[i][k + 1];
    return (uint16_t)(a + ((b - a) * f) / TABLA_PASO);
}

float IRAM_ATTR ulp_enc_us(uint32_t ciclos_ulp)
{
    return (float)ciclos_ulp * s_us_por_ciclo;
}

void IRAM_ATTR ulp_enc_latido(void)
{
    ULP(latido) = ULP(latido) + 1;
}

void ulp_enc_vigilancia(bool activa)
{
    if (s_listo) {
        ULP(armado) = activa ? 1u : 0u;
    }
}

void ulp_enc_confirmar(void)
{
    if (s_listo) {
        ULP(confirmacion) = ULP(alarmas);
    }
}

uint32_t ulp_enc_alarmas(void)
{
    return s_listo ? ULP(alarmas) : 0;
}

bool ulp_enc_calibrar(void)
{
    if (!s_listo) {
        return false;
    }
    ulp_enc_muestra_t m;
    if (!ulp_enc_leer(&m)) {
        return false;
    }
    int64_t t = esp_timer_get_time();
    bool hecho = false;
    if (s_cal_hay && (t - s_cal_t_us) >= CAL_MIN_US) {
        float mhz = (float)(uint32_t)(m.ccount - s_cal_ccount) / (float)(t - s_cal_t_us);
        if (mhz > 8.0f && mhz < 40.0f) { /* fuera de esto, el ULP se detuvo o algo raro: no tocar */
            if (!s_calibrado) {
                /* Primera vez: si las 3 conversiones no caben con holgura en la
                 * ronda, alargarla (seccion 4.8.3). */
                float conv_us = (float)ULP(conv_max) / mhz;
                if (conv_us > 0.8f * (float)s_cfg.ronda_us && s_cfg.ronda_us < RONDA_LARGA_US) {
                    s_cfg.ronda_us = RONDA_LARGA_US;
                    fijar_limites();
                }
            }
            s_mhz = mhz;
            s_us_por_ciclo = 1.0f / mhz;
            ULP(ciclos_ronda) = ciclos_para(s_cfg.ronda_us, mhz);
            s_calibrado = true;
            hecho = true;
        }
    }
    s_cal_ccount = m.ccount;
    s_cal_t_us = t;
    s_cal_hay = true;
    return hecho;
}

void ulp_enc_diag(ulp_enc_diag_t *d)
{
    memset(d, 0, sizeof(*d));
    d->listo = s_listo;
    d->calibrado = s_calibrado;
    d->mhz = s_mhz;
    d->ronda_us = s_cfg.ronda_us;
    d->reintentos = s_reintentos;
    d->fallidas = s_fallidas;
    if (!s_listo) {
        return;
    }
    d->ronda = ULP(ronda);
    d->ciclos_ronda = ULP(ciclos_ronda);
    d->conv_ultimo = ULP(conv_ultimo);
    d->conv_max = ULP(conv_max);
    d->trabajo_max = ULP(trabajo_max);
    d->rondas_largas = ULP(rondas_largas);
    d->armado = ULP(armado);
    d->alarmas = ULP(alarmas);
    d->confirmacion = ULP(confirmacion);
    d->vig_estado = ULP(vig_estado);
    d->vig_sin_latido = ULP(vig_sin_latido);
    d->vig_rondas_aviso = ULP(vig_rondas_aviso);
    d->limite_aviso = ULP(limite_aviso);
    d->limite_reinicio = ULP(limite_reinicio);
}
