/*
 * Striker v3 - programa del ULP-RISC-V (P4b).
 *
 * Corre en el coprocesador de bajo consumo del ESP32-S3, sin FPU y sin
 * interrupciones, en un lazo sin fin. En cada ronda (250 us por defecto):
 *  1. Lee los 3 encoders AS5600 en el ADC1 (el ULP es el unico dueno del ADC1).
 *  2. Publica la ronda en la memoria RTC lenta con un seqlock: escribe
 *     "secuencia" impar, los datos y "secuencia" par. Quien lee nunca bloquea
 *     al ULP y el ULP nunca espera a nadie.
 *  3. Con los motores armados, vigila el latido de T_ctrl: si no cambia en
 *     limite_aviso rondas (60 ms), avisa a la CPU con una interrupcion; si la
 *     CPU no confirma el aviso en limite_reinicio rondas mas (100 ms), reinicia
 *     el chip. Es el unico vigilante que sigue andando si los dos nucleos se
 *     bloquean.
 * Diseno: docs/striker_v3/04_memoria_ulp.md, seccion 4.8 (la bateria no se
 * mide en la Entrega 2: D18). La CPU usa estas variables con el prefijo ulp_
 * (encabezado ulp_main.h que genera ESP-IDF). Todas son de 32 bits.
 */
#include <stdint.h>

#include "soc/rtc_cntl_reg.h"
#include "ulp_riscv_adc_ulp_core.h"
#include "ulp_riscv_register_ops.h"
#include "ulp_riscv_utils.h"

#define VIG_MAGIA 0x56494731u /* "VIG1": el ULP reinicio el chip */

enum { VIG_NORMAL = 0, VIG_AVISO, VIG_CONFIRMADO, VIG_REINICIO };

/* Configuracion: la escribe la CPU antes de arrancar el ULP. ciclos_ronda y
 * los dos limites pueden cambiar despues (se leen en cada ronda). */
volatile uint32_t canal[3] = {4, 5, 6};
volatile uint32_t ciclos_ronda = 4375;  /* 250 us con el reloj nominal de 17,5 MHz */
volatile uint32_t limite_aviso = 240;   /* rondas sin latido antes de avisar */
volatile uint32_t limite_reinicio = 400; /* rondas sin confirmacion antes de reiniciar */

/* Ronda publicada (seqlock). ccount: contador de ciclos del ULP al empezar la
 * ronda; con el, la CPU calibra el reloj del ULP y mide el tiempo entre dos
 * muestras. */
volatile uint32_t secuencia;
volatile uint32_t ronda;
volatile uint32_t ccount;
volatile uint32_t crudo[3];
volatile uint32_t invalidos; /* bit i = lectura fallida del encoder i */

/* Medidas del propio ULP, en ciclos de su reloj. */
volatile uint32_t conv_ultimo;   /* las 3 conversiones de la ultima ronda */
volatile uint32_t conv_max;
volatile uint32_t trabajo_max;   /* ronda completa sin la espera */
volatile uint32_t rondas_largas; /* rondas que no cupieron en ciclos_ronda */

/* Vigilancia. latido, armado y confirmacion los escribe la CPU. */
volatile uint32_t latido;        /* T_ctrl lo sube en cada activacion */
volatile uint32_t armado;        /* 1 = motores armados: vigilancia activa */
volatile uint32_t confirmacion;  /* la CPU copia aqui "alarmas" al atender un aviso */
volatile uint32_t alarmas;       /* avisos dados desde que arranco el ULP */
volatile uint32_t vig_estado;    /* VIG_NORMAL, VIG_AVISO, ... */
volatile uint32_t vig_sin_latido;      /* rondas sin latido, ahora */
volatile uint32_t vig_rondas_aviso;    /* rondas sin latido al dar el ultimo aviso */
volatile uint32_t vig_rondas_reinicio; /* rondas sin latido al reiniciar el chip */
volatile uint32_t vig_magia;           /* VIG_MAGIA si este ULP reinicio el chip */

/* El compilador no puede mover lecturas ni escrituras a traves de esto. El
 * ULP ejecuta en orden y sin cache: basta para el seqlock. */
static inline void barrera(void)
{
    __asm__ volatile("" ::: "memory");
}

static inline uint32_t ciclos(void)
{
    return (uint32_t)ULP_RISCV_GET_CCOUNT();
}

int main(void)
{
    uint32_t inicio = ciclos();
    uint32_t latido_visto = latido;
    uint32_t sin_latido = 0;
    uint32_t tras_aviso = 0;

    for (;;) {
        /* 1. Encoders: tres conversiones del ADC1. */
        uint32_t c0 = ciclos();
        uint32_t r[3];
        uint32_t inv = 0;
        for (int i = 0; i < 3; i++) {
            int32_t v = ulp_riscv_adc_read_channel(ADC_UNIT_1, (int)canal[i]);
            if (v < 0) {
                inv |= 1u << i;
                r[i] = 0;
            } else {
                r[i] = (uint32_t)v;
            }
        }
        uint32_t conv = ciclos() - c0;
        conv_ultimo = conv;
        if (conv > conv_max) {
            conv_max = conv;
        }

        /* 2. Publicar la ronda (seqlock). */
        secuencia = secuencia + 1; /* impar: escribiendo */
        barrera();
        crudo[0] = r[0];
        crudo[1] = r[1];
        crudo[2] = r[2];
        invalidos = inv;
        ccount = inicio;
        ronda = ronda + 1;
        barrera();
        secuencia = secuencia + 1; /* par: lista */

        /* 3. Vigilancia del latido de T_ctrl. */
        uint32_t estado = vig_estado;
        if (estado != VIG_REINICIO) {
            if (armado == 0) {
                sin_latido = 0;
                latido_visto = latido;
                estado = VIG_NORMAL;
            } else {
                uint32_t l = latido;
                if (l != latido_visto) {
                    latido_visto = l;
                    sin_latido = 0;
                    estado = VIG_NORMAL;
                } else {
                    sin_latido++;
                }
                if (estado == VIG_NORMAL && sin_latido >= limite_aviso) {
                    estado = VIG_AVISO;
                    tras_aviso = 0;
                    vig_rondas_aviso = sin_latido;
                    alarmas = alarmas + 1;
                    ulp_riscv_wakeup_main_processor(); /* interrupcion a la CPU */
                } else if (estado == VIG_AVISO) {
                    if (confirmacion == alarmas) {
                        estado = VIG_CONFIRMADO; /* la CPU atendio el aviso: no se reinicia */
                    } else if (++tras_aviso >= limite_reinicio) {
                        /* Nadie atendio el aviso: reiniciar el chip. Antes, dejar
                         * constancia y desarmar, para no repetirlo. */
                        vig_rondas_reinicio = sin_latido;
                        vig_magia = VIG_MAGIA;
                        armado = 0;
                        vig_estado = VIG_REINICIO;
                        barrera();
                        REG_SET_BIT(RTC_CNTL_OPTIONS0_REG, RTC_CNTL_SW_SYS_RST);
                        estado = VIG_REINICIO;
                    }
                }
            }
            vig_estado = estado;
        }
        vig_sin_latido = sin_latido;

        /* 4. Esperar el fin de la ronda: periodo fijo con el contador de ciclos
         * (la resta sin signo funciona aunque el contador de la vuelta). */
        uint32_t trabajo = ciclos() - inicio;
        if (trabajo > trabajo_max) {
            trabajo_max = trabajo;
        }
        uint32_t periodo = ciclos_ronda;
        if (trabajo >= periodo) {
            rondas_largas = rondas_largas + 1;
            inicio = ciclos(); /* sin rafagas: la siguiente empieza ya */
        } else {
            while ((uint32_t)(ciclos() - inicio) < periodo) {
            }
            inicio += periodo;
        }
    }
    return 0;
}
