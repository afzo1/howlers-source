/*
 * Striker v3 - motores para el codigo en C (P4a y P5a).
 *
 * Envuelve el objeto EscMotors (striker::IMotors, componente bldc_pwm) del
 * robot elegido en menuconfig, la logica de las ordenes de prueba
 * (prueba_motor.h) y, desde P5a, el PID de cada rueda (striker::PidExt) con
 * su medida y el registro del escalon. Quien llama que:
 *   T_ctrl:       motores_iniciar() antes del gptimer; motores_ciclo() en cada
 *                 activacion, despues de encoders_ciclo(); motores_parar() si
 *                 pierde activaciones.
 *   T_supervisor: motores_armar() y motores_desarmar() al cambiar de modo;
 *                 motores_publicar_ganancias(); motores_metricas().
 *   Consola:      motores_estado(), motores_registro(), motores_muestra().
 * Sin robot elegido no se toca ningun pin y las ordenes se rechazan.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "escalon.h"
#include "prueba_motor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Robot de menuconfig. */
bool motores_hay_robot(void);
const char *motores_robot_nombre(void);
const char *motores_nombre(int i); /* "derecho (R)", ... */

/* T_ctrl, una vez y antes de arrancar el gptimer: configura los ESC con pulsos
 * de parada. Sin robot no hace nada. Devuelve false si habia robot y fallo. */
bool motores_iniciar(void);
bool motores_listos(void);    /* ESC configurados */
bool motores_inicio_ok(void); /* false si habia robot y la configuracion fallo */
const char *motores_error(void);

/* T_supervisor. motores_desarmar() escribe la parada en el acto (Core 0). */
void motores_armar(void);
void motores_desarmar(void);
bool motores_armados(void);

/* T_ctrl (IRAM): aplica la orden de prueba vigente o la parada. ahora_ms es el
 * reloj de T_ctrl (activaciones + perdidas). Con una orden de velocidad corre
 * el PID de su rueda con la medida filtrada como en el banco. */
void motores_ciclo(uint32_t ahora_ms);
/* T_ctrl (IRAM): parada y fin de la orden activa (activaciones perdidas). */
void motores_parar(void);
/* T_ctrl (IRAM): orden de prueba activa (0 = ninguna) y cuanto le falta,
 * segun el ultimo motores_ciclo(). La usan los encoders para medirla (P4b). */
uint32_t motores_orden_ctrl(uint32_t *restante_ms);

/* Limites de las ordenes de prueba (menuconfig). */
int motores_limite_pct(void);
int motores_limite_ms(void);

/* Anchos que daria una potencia con signo (para mostrarlos). */
void motores_anchos(float pct, uint16_t *acelerador_us, uint16_t *sentido_us);

/* Lo que publica T_ctrl. fin = (seq << 8) | motivo (pm_fin_t) de la ultima
 * orden que termino; se lee de una vez. */
uint32_t motores_orden_activa(void);
uint32_t motores_fin(void);

typedef struct {
    bool hay_robot;
    bool listos;
    bool armados;
    const char *robot;
    int limite_pct;
    int limite_ms;
    uint16_t periodo_us;
    uint16_t parada_us;
    uint16_t paso_us;
    struct {
        const char *nombre;
        int8_t pin_acelerador;
        int8_t pin_sentido;
        uint8_t grupo;
        uint16_t acelerador_us; /* ultimo ancho escrito */
        uint16_t sentido_us;
    } motor[3];
    uint32_t seq_activa;
    uint8_t tipo_activa;     /* tipo_orden_t */
    uint8_t rueda_activa;    /* ORDEN_VELOCIDAD */
    float pct_activa[3];
    float consigna_activa;   /* ORDEN_VELOCIDAD, rad/s */
    uint32_t restante_ms;
    uint32_t aplicadas;
    uint32_t terminadas[PM_FIN_N];
} motores_estado_t;

void motores_estado(motores_estado_t *e);

/* Texto corto del motivo: "tiempo cumplido", "salida del modo armado", ... */
const char *motores_texto_fin(uint8_t motivo);

/* P6b: medida (rad/s) y salida (%) del PID de cada rueda en la ultima orden de
 * Teleop o Ruta, para el registro de la ruta. */
void motores_nav_ruedas(float medida[3], float salida[3]);
/* P6b: la ultima rueda cortada por atasco en Teleop, Ruta o Autotune (0 = R,
 * 1 = L, 2 = B; -1 = ninguna) y su consigna, medida y salida en ese momento. */
int motores_ultimo_atasco(float *consigna, float *medida, float *salida);

/* P7 (7.5, consigna vencida): lo que vio T_ctrl la ultima vez que una consigna
 * de T_nav se le vencio (horas de esp_timer en us). seq sube con cada evento. */
typedef struct {
    uint32_t seq;
    int64_t ultima_us;  /* hora de la ultima consigna (la que se vencio) */
    int64_t vencida_us; /* primer ciclo con ella vencida: ruedas a cero */
    int64_t fin_us;     /* fin de la orden por falta de consignas (0 si no hubo) */
} motores_vencida_t;
void motores_consigna_vencida(motores_vencida_t *v);

/* ---------------------------------------------------------------------- */
/* PID de rueda (P5a)                                                      */
/* ---------------------------------------------------------------------- */

/* ---------------------------------------------------------------------- */
/* Autotuning (P5b)                                                        */
/* ---------------------------------------------------------------------- */

/* Limite de potencia de la trayectoria de excitacion (menuconfig). */
int motores_limite_autotune_pct(void);
/* Duracion de la trayectoria de excitacion, en ms (la del banco). */
uint32_t motores_duracion_autotune_ms(void);
/* Pasada en curso o la ultima: ms recorridos, tramo (0..3; 4 = termino) y
 * muestras puestas en sb_autotune y perdidas por buffer lleno. */
typedef struct {
    uint32_t ms;
    uint8_t tramo;
    uint32_t muestras;
    uint32_t perdidas;
} motores_autotune_t;
void motores_autotune(motores_autotune_t *a);

/* Ganancias del banco para el robot elegido (rueda 0..2). */
void motores_ganancias_banco(int i, float *kp, float *ki, float *kd);
/* Ganancias con que arranca el PID (robot.cpp: las del banco ajustadas en el
 * robot), rueda 0..2. */
void motores_ganancias_iniciales(int i, float *kp, float *ki, float *kd);
/* Rango que acepta T_supervisor (y el autotuning en P5b): finitas, Kp de 0 a
 * 20 y Ki y Kd de 0 a 0,5. */
bool motores_ganancias_validas(float kp, float ki, float kd);
/* T_supervisor: pone las ganancias de las tres ruedas en mb_gains. T_ctrl las
 * toma al empezar cada orden de velocidad, nunca a mitad de una. */
void motores_publicar_ganancias(const float kp[3], const float ki[3], const float kd[3], uint32_t version,
                                uint8_t fuente);

/* Registro de la ultima orden de velocidad: T_ctrl guarda, una vez por ms, la
 * medida que vio el PID y su salida (hasta motores_limite_ms() muestras). */
#define MOTORES_REG_ESCALA 0.01f /* las muestras van en centesimas de rad/s y de % */
typedef struct {
    uint32_t seq;          /* orden registrada (0 = ninguna todavia) */
    uint32_t version;      /* sube con cada registro nuevo */
    bool completo;         /* la orden ya termino */
    uint8_t motivo;        /* pm_fin_t con que termino */
    uint8_t rueda;         /* 0..2 */
    float consigna_rad_s;
    float limite_pct;
    float kp, ki, kd;      /* ganancias con que corrio */
    uint32_t n;            /* muestras (ms) */
} motores_registro_t;

/* Copia coherente de la cabecera. false si nunca hubo una orden de velocidad. */
bool motores_registro(motores_registro_t *r);
/* T_supervisor, cuando termina la orden seq: su cabecera y sus metricas.
 * false si el registro es de otra orden, no ha terminado o es muy corto. */
bool motores_metricas(uint32_t seq, motores_registro_t *r, escalon_metricas_t *m);
/* Consola: muestra i del registro 'version'. false si ya cambio o i >= n. */
/* giro_rad: cuanto giro la rueda desde el inicio del escalon, sin filtrar
 * (centesimas de rad; hasta +-327 rad). */
bool motores_muestra(uint32_t version, uint32_t i, float *medida_rad_s, float *salida_pct, float *giro_rad);

#ifdef __cplusplus
}
#endif
