/*
 * Striker v3 - motores para el codigo en C (P4a).
 *
 * Envuelve el objeto EscMotors (striker::IMotors, componente bldc_pwm) del
 * robot elegido en menuconfig y la logica de las ordenes de prueba
 * (prueba_motor.h). Quien llama que:
 *   T_ctrl:       motores_iniciar() antes del gptimer; motores_ciclo() en cada
 *                 activacion; motores_parar() si pierde activaciones.
 *   T_supervisor: motores_armar() y motores_desarmar() al cambiar de modo.
 *   Consola:      motores_estado().
 * Sin robot elegido no se toca ningun pin y las ordenes se rechazan.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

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
 * reloj de T_ctrl (activaciones + perdidas). */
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
    float pct_activa[3];
    uint32_t restante_ms;
    uint32_t aplicadas;
    uint32_t terminadas[PM_FIN_CORTADA + 1];
} motores_estado_t;

void motores_estado(motores_estado_t *e);

/* Texto corto del motivo: "tiempo cumplido", "salida del modo armado", ... */
const char *motores_texto_fin(uint8_t motivo);

#ifdef __cplusplus
}
#endif
