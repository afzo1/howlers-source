/*
 * Prueba en la PC (sin placa) del programa del ULP, ulp/ulp_main.c: rondas,
 * seqlock y vigilante del latido de T_ctrl.
 *
 * Compila el programa tal cual con sustitutos de los encabezados del ULP
 * (test/sustitutos/). El reloj del ULP es simulado: cada lectura del
 * contador avanza 10 ciclos y cada conversion del ADC 500. En cada
 * conversion corre lo que haria la CPU en ese instante (latido de T_ctrl
 * cada 1 ms, armar, desarmar, confirmar el aviso). El contador empieza 5 ms
 * antes de dar la vuelta a 32 bits, para probar que las restas sin signo
 * aguantan la vuelta. Uso: test/probar_en_pc.sh
 */
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define main programa_ulp
#include "../ulp/ulp_main.c"
#undef main

#define CICLOS_MS     17500u /* 1 ms con el reloj nominal de 17,5 MHz */
#define CICLOS_ADC    500u   /* una conversion simulada */
#define NUNCA         -1.0

/* ---------------------------------------------------------------------- */
/* Lo que hace la CPU en cada escenario (tiempos en ms desde el arranque). */

typedef struct {
    const char *nombre;
    double durar_ms;
    double armar_ms;          /* NUNCA: no se arma */
    double cortar_latido_ms;  /* T_ctrl deja de latir */
    double volver_latido_ms;  /* T_ctrl vuelve a latir */
    double confirmar_tras_ms; /* tras cada aviso; NUNCA: no confirma */
    double desarmar_tras_ms;  /* tras el primer aviso; NUNCA: no desarma */
    double rearmar_tras_ms;   /* tras desarmar; NUNCA: no vuelve a armar */
    uint32_t ciclos_ronda;    /* 0: el valor inicial del programa */
} escenario_t;

static escenario_t s_esc;
static uint64_t s_t;      /* reloj simulado, en ciclos (64 bits: no da la vuelta) */
static uint64_t s_t0;
static jmp_buf s_salir;
static int s_fallos;

static uint64_t s_proximo_latido;
static uint64_t s_ultimo_latido;
static bool s_armado_hecho;
static bool s_desarmado;
static uint64_t s_t_desarme;
static bool s_rearmado;
static uint32_t s_avisos;
static uint64_t s_t_aviso[8];
static uint32_t s_confirmados;
static int s_reinicios;
static uint64_t s_t_reinicio;
static uint32_t s_ccount_1;   /* ccount publicado en la ronda 1 */
static bool s_hay_ccount_1;
static uint32_t s_seq_impar;  /* veces que la CPU vio "secuencia" impar fuera de la publicacion */
static uint32_t s_seq_desfase;

static uint64_t ciclos_de(double ms)
{
    return (uint64_t)(ms * CICLOS_MS);
}

static double ms_de(uint64_t ciclos)
{
    return (double)ciclos / CICLOS_MS;
}

static bool paso(double cuando_ms)
{
    return cuando_ms >= 0.0 && s_t >= s_t0 + ciclos_de(cuando_ms);
}

static void cpu(void)
{
    if (s_t >= s_t0 + ciclos_de(s_esc.durar_ms)) {
        longjmp(s_salir, 2);
    }
    /* El ULP no esta publicando: la secuencia debe ser par y el doble de la ronda. */
    if (secuencia & 1u) {
        s_seq_impar++;
    }
    if (secuencia != 2u * ronda) {
        s_seq_desfase++;
    }
    if (ronda >= 1 && !s_hay_ccount_1) {
        s_ccount_1 = ccount;
        s_hay_ccount_1 = true;
    }
    if (!s_armado_hecho && paso(s_esc.armar_ms)) {
        armado = 1;
        s_armado_hecho = true;
    }
    bool late = !paso(s_esc.cortar_latido_ms) || paso(s_esc.volver_latido_ms);
    if (s_t >= s_proximo_latido) {
        if (late) {
            latido = latido + 1;
            s_ultimo_latido = s_t;
        }
        while (s_proximo_latido <= s_t) {
            s_proximo_latido += CICLOS_MS;
        }
    }
    if (s_avisos > s_confirmados && s_esc.confirmar_tras_ms >= 0.0 &&
        s_t >= s_t_aviso[s_avisos - 1] + ciclos_de(s_esc.confirmar_tras_ms)) {
        confirmacion = alarmas;
        s_confirmados = s_avisos;
    }
    if (s_avisos > 0 && !s_desarmado && s_esc.desarmar_tras_ms >= 0.0 &&
        s_t >= s_t_aviso[0] + ciclos_de(s_esc.desarmar_tras_ms)) {
        armado = 0;
        s_desarmado = true;
        s_t_desarme = s_t;
    }
    if (s_desarmado && !s_rearmado && s_esc.rearmar_tras_ms >= 0.0 &&
        s_t >= s_t_desarme + ciclos_de(s_esc.rearmar_tras_ms)) {
        armado = 1;
        s_rearmado = true;
    }
}

/* ---------------------------------------------------------------------- */
/* Sustitutos del hardware que usa el programa. */

uint32_t sustituto_ccount(void)
{
    s_t += 10;
    return (uint32_t)s_t;
}

int32_t ulp_riscv_adc_read_channel(adc_unit_t adc_n, int channel)
{
    (void)adc_n;
    cpu();
    s_t += CICLOS_ADC;
    return 1000 + channel;
}

void ulp_riscv_wakeup_main_processor(void)
{
    if (s_avisos < 8) {
        s_t_aviso[s_avisos] = s_t;
    }
    s_avisos++;
}

void sustituto_reg_set_bit(uint32_t reg, uint32_t bit)
{
    if (reg == RTC_CNTL_OPTIONS0_REG && (bit & RTC_CNTL_SW_SYS_RST)) {
        s_reinicios++;
        s_t_reinicio = s_t;
        longjmp(s_salir, 1); /* el chip se reinicia: el programa no sigue */
    }
}

/* ---------------------------------------------------------------------- */

static void revisar(bool ok, const char *que)
{
    if (!ok) {
        printf("  FALLO: %s\n", que);
        s_fallos++;
    }
}

/* Deja la memoria del ULP como despues de ulp_riscv_load_binary y de
 * ulp_enc_iniciar (ceros y la configuracion), y corre el escenario. */
static void correr(escenario_t e)
{
    s_esc = e;
    canal[0] = 4;
    canal[1] = 5;
    canal[2] = 6;
    ciclos_ronda = e.ciclos_ronda ? e.ciclos_ronda : 4375;
    limite_aviso = 240;
    limite_reinicio = 400;
    secuencia = ronda = ccount = invalidos = 0;
    crudo[0] = crudo[1] = crudo[2] = 0;
    conv_ultimo = conv_max = trabajo_max = rondas_largas = 0;
    latido = armado = confirmacion = alarmas = 0;
    vig_estado = vig_sin_latido = vig_rondas_aviso = vig_rondas_reinicio = vig_magia = 0;

    s_t0 = s_t = 0x100000000ull - 5u * CICLOS_MS; /* 5 ms antes de la vuelta */
    s_proximo_latido = s_t0;
    s_ultimo_latido = s_t0;
    s_armado_hecho = s_desarmado = s_rearmado = s_hay_ccount_1 = false;
    s_avisos = s_confirmados = s_seq_impar = s_seq_desfase = 0;
    s_reinicios = 0;
    if (setjmp(s_salir) == 0) {
        programa_ulp();
    }
    printf("%s: %lu rondas, %u avisos, %d reinicios\n", e.nombre, (unsigned long)ronda, s_avisos, s_reinicios);
    revisar(s_seq_impar == 0, "secuencia impar fuera de la publicacion");
    revisar(s_seq_desfase == 0, "secuencia distinta de 2 x ronda");
    revisar(crudo[0] == 1004 && crudo[1] == 1005 && crudo[2] == 1006, "crudo no son los canales 4, 5 y 6");
    revisar(invalidos == 0, "lecturas invalidas");
}

int main(void)
{
    const double avisar_ms = 240 * 0.25;   /* 60 ms */
    const double reiniciar_ms = 400 * 0.25; /* 100 ms mas */

    /* 1. Desarmado: rondas de periodo fijo, sin avisos. */
    correr((escenario_t){"desarmado 1 s", 1000, NUNCA, NUNCA, NUNCA, NUNCA, NUNCA, NUNCA, 0});
    revisar(ronda >= 3999 && ronda <= 4001, "unas 4000 rondas en 1 s");
    revisar((uint32_t)(ccount - s_ccount_1) == (ronda - 1) * 4375u, "periodo de 4375 ciclos exacto (con la vuelta del contador)");
    revisar(rondas_largas == 0, "rondas largas");
    revisar(conv_ultimo == 3 * CICLOS_ADC + 10, "conv_ultimo = 3 conversiones");
    revisar(s_avisos == 0 && s_reinicios == 0 && vig_estado == VIG_NORMAL, "aviso o reinicio sin armar");

    /* 2. Armado con latido cada 1 ms: nunca avisa. */
    correr((escenario_t){"armado con latido", 1000, 10, NUNCA, NUNCA, NUNCA, NUNCA, NUNCA, 0});
    revisar(s_avisos == 0 && s_reinicios == 0, "aviso con latido");
    revisar(vig_sin_latido <= 5 && vig_estado == VIG_NORMAL, "cuenta sin latido alta con latido");

    /* 3. T_ctrl deja de latir y la CPU confirma 1 ms despues: un aviso a los
     * 60 ms y ningun reinicio. */
    correr((escenario_t){"sin latido, confirma", 1500, 10, 300, NUNCA, 1, NUNCA, NUNCA, 0});
    double t_aviso = ms_de(s_t_aviso[0] - s_ultimo_latido);
    printf("  aviso a los %.2f ms del ultimo latido (rondas %lu)\n", t_aviso, (unsigned long)vig_rondas_aviso);
    revisar(s_avisos == 1, "un solo aviso");
    revisar(t_aviso > avisar_ms - 0.5 && t_aviso < avisar_ms + 0.5, "aviso a los 60 ms");
    revisar(vig_rondas_aviso == 240, "aviso a las 240 rondas");
    revisar(s_reinicios == 0 && vig_estado == VIG_CONFIRMADO, "reinicio pese a la confirmacion");

    /* 4. Nadie confirma ni desarma (los dos nucleos colgados): reinicio a los
     * 100 ms del aviso, con la marca para el siguiente arranque. */
    correr((escenario_t){"sin latido, nadie atiende", 1500, 10, 300, NUNCA, NUNCA, NUNCA, NUNCA, 0});
    double t_reinicio = ms_de(s_t_reinicio - s_t_aviso[0]);
    printf("  reinicio a los %.2f ms del aviso (rondas %lu)\n", t_reinicio, (unsigned long)vig_rondas_reinicio);
    revisar(s_avisos == 1 && s_reinicios == 1, "un aviso y un reinicio");
    revisar(t_reinicio > reiniciar_ms - 0.5 && t_reinicio < reiniciar_ms + 0.5, "reinicio a los 100 ms del aviso");
    revisar(vig_rondas_aviso == 240 && vig_rondas_reinicio == 640, "rondas del aviso y del reinicio");
    revisar(vig_magia == VIG_MAGIA && armado == 0 && vig_estado == VIG_REINICIO, "marca y desarme antes del reinicio");

    /* 5. La CPU desarma 20 ms despues del aviso (pasa a Falla) sin confirmar:
     * desarmar basta, no hay reinicio. */
    correr((escenario_t){"desarma sin confirmar", 1000, 10, 300, NUNCA, NUNCA, 20, NUNCA, 0});
    revisar(s_avisos == 1 && s_reinicios == 0, "reinicio pese al desarme");
    revisar(armado == 0 && vig_estado == VIG_NORMAL, "vigilante no vuelve a la normalidad al desarmar");

    /* 6. Lo normal: confirma 1 ms despues de cada aviso, desarma a los 20 ms y
     * se vuelve a armar 200 ms despues, aun sin latido: segundo aviso a los
     * 60 ms del rearme. Ningun reinicio. */
    correr((escenario_t){"desarma y rearma", 1500, 10, 300, NUNCA, 1, 20, 200, 0});
    revisar(s_reinicios == 0, "reinicio pese a confirmar");
    revisar(s_avisos == 2, "segundo aviso tras rearmar");
    if (s_avisos >= 2) {
        double t2 = ms_de(s_t_aviso[1] - s_t_desarme) - 200;
        printf("  segundo aviso a los %.2f ms del rearme\n", t2);
        revisar(t2 > avisar_ms - 0.5 && t2 < avisar_ms + 0.5, "segundo aviso a los 60 ms del rearme");
    }

    /* 7. T_ctrl vuelve a latir 80 ms despues de cortarse (tras el aviso, antes
     * del reinicio) y nadie confirma: vuelve a la normalidad sin reiniciar. */
    correr((escenario_t){"vuelve el latido", 1000, 10, 300, 380, NUNCA, NUNCA, NUNCA, 0});
    revisar(s_avisos == 1 && s_reinicios == 0 && vig_estado == VIG_NORMAL, "no vuelve a la normalidad");

    /* 8. Ronda mas corta que el trabajo: cuenta las rondas largas y no hace
     * rafagas (cada ronda empieza al terminar la anterior). */
    correr((escenario_t){"rondas largas", 100, NUNCA, NUNCA, NUNCA, NUNCA, NUNCA, NUNCA, 1000});
    revisar(rondas_largas == ronda, "todas las rondas largas");
    revisar(trabajo_max >= 3 * CICLOS_ADC && trabajo_max < 1000 + 3 * CICLOS_ADC, "trabajo maximo razonable");

    if (s_fallos) {
        printf("prueba_ulp: %d fallos\n", s_fallos);
        return 1;
    }
    printf("prueba_ulp: todo bien\n");
    return 0;
}
