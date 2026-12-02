/*
 * Striker v3 - datos que viajan entre tareas por las primitivas de FreeRTOS
 * (Entrega 1, tabla de la seccion 3.4 de 03_freertos_tiempo_real.md).
 *
 * Todas las estructuras son de tamano fijo y se copian byte a byte: sin
 * punteros ni memoria dinamica. Las que todavia no usa nadie quedan con el
 * tamano del diseno, para que la memoria ya este reservada desde P3b.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* ---------------------------------------------------------------------- */
/* Comandos para T_supervisor (cola q_cmd)                                */
/* ---------------------------------------------------------------------- */

typedef enum {
    ORIGEN_RED = 0,  /* datagrama UDP de la PC (T_net) */
    ORIGEN_CONSOLA,  /* comando escrito en la consola */
    ORIGEN_AUTOTUNE, /* aviso de T_autotune (P5b) */
} origen_t;

typedef enum {
    CMD_LATIDO = 0,     /* latido de la PC: {"t":"hb","seq":N} */
    CMD_MODO,           /* pedir un modo; arg = modo_t pedido */
    CMD_PARAR,          /* volver a Idle */
    CMD_REARMAR,        /* salir de Falla, si la causa ya no esta */
    CMD_SIMULAR,        /* solo consola; arg = sim_t */
    CMD_REINICIAR_ENLACE, /* solo consola: borra las medidas del enlace */
    CMD_MOTOR,          /* solo consola (P4a): prueba de un motor en Calibracion;
                           arg = motor (1..3), valor = % con signo, duracion_ms */
    CMD_PRUEBA_VIGILANCIA, /* solo consola (P4b): T_ctrl deja de latir y el aviso
                              del ULP no se confirma: el ULP reinicia el chip */
    CMD_ESCALON,        /* solo consola (P5a): escalon de velocidad con el PID en
                           Calibracion; arg = rueda (1..3), f[0] = consigna en
                           rad/s, duracion_ms */
    CMD_GANANCIAS,      /* solo consola (P5a): ganancias del PID de una rueda;
                           arg = rueda (1..3) y f = Kp, Ki, Kd, o arg = 0: las del banco */
    CMD_AUTOTUNE,       /* consola (P5b) o red (P6a): sesion de autotuning con el
                           servidor; ip_servidor (orden de la red), f[0] = escala
                           de la trayectoria, f[1] = limite (0 = el de siempre),
                           arg = 1: solo datos (una pasada, sin pedir ganancias,
                           para data_logger_server.py), duracion_ms = puerto del
                           servidor (0 = el de menuconfig) */
    CMD_AUTOTUNE_EVENTO, /* de T_autotune (P5b): arg = at_evento_t, seq = sesion,
                            valor = codigo del error */
    CMD_VEL,            /* consola (P6b): teleoperacion por un tiempo; f = vx, vy
                           (m/s) y w (rad/s) del cuerpo, duracion_ms y valor =
                           limite de potencia en %. Red (P6a): lo mismo sin
                           duracion; cada 'vel' vale 250 ms (ver supervisor.c) */
    CMD_RUTA,           /* consola (P6b) o red (P6a): una ruta; arg = ruta_t, f[0] =
                           largo o radio (m), f[1] = rumbo (rad) de la recta o
                           vueltas, f[2] = velocidad (m/s), valor = limite en %;
                           RUTA_PUNTOS: duracion_ms = version de los puntos que
                           guardo T_net (red_puntos) */
} tipo_cmd_t;

/* Rutas que se piden por consola (P6b) o por la red (P6a). */
typedef enum {
    RUTA_RECTA = 1,
    RUTA_CIRCULO_ANTIHORARIO,
    RUTA_CIRCULO_HORARIO,
    RUTA_OCHO,
    RUTA_CUADRADO, /* por puntos: lado f[0] a la velocidad f[2], hacia la izquierda */
    RUTA_PUNTOS,   /* red (P6a): los puntos (x, y, theta, t) que guardo T_net */
} ruta_t;

/* Simulaciones. "sensores" solo sin robot (segunda placa, como en P3b): con
 * robot, encoders (P4b) e IMU (P4c) son reales. "imu muda" hace que T_imu no
 * envie el pedido, como si la IMU no respondiera (escenario E5 del plan).
 * "estimador" se quita en P6b. */
typedef enum {
    SIM_SENSORES_OFF = 0,
    SIM_SENSORES_ON,
    SIM_SENSORES_FALLA, /* ademas de apagarlos, provoca una falla de sensores */
    SIM_ESTIMADOR_OFF,
    SIM_ESTIMADOR_ON,
    SIM_IMU_MUDA,       /* T_imu deja de enviar el pedido */
    SIM_IMU_NORMAL,     /* vuelve a enviarlo */
} sim_t;

typedef struct {
    uint8_t tipo;    /* tipo_cmd_t */
    uint8_t origen;  /* origen_t */
    uint8_t arg;     /* depende del tipo */
    uint8_t con_seq; /* 1 si el datagrama traia "seq": hay que responder con un ack */
    uint32_t seq;
    int64_t t_us;    /* llegada (esp_timer_get_time) */
    uint32_t ip;     /* remitente (orden de red), solo ORIGEN_RED */
    uint16_t puerto; /* remitente (orden del host) */
    int16_t valor;   /* CMD_MOTOR: potencia en % con signo (negativa = atras) */
    uint32_t duracion_ms; /* CMD_MOTOR y CMD_ESCALON */
    uint32_t ip_servidor; /* CMD_AUTOTUNE: IP del servidor, en el orden de la red */
    float f[3];      /* CMD_ESCALON: consigna; CMD_GANANCIAS: Kp, Ki, Kd */
} comando_t; /* 48 B; el diseno permite hasta 64 B */

/* ---------------------------------------------------------------------- */
/* Fallas                                                                  */
/* ---------------------------------------------------------------------- */

typedef enum {
    FALLA_NINGUNA = 0,
    FALLA_ARRANQUE, /* InitFailed: hay que reiniciar la placa */
    FALLA_SENSORES, /* SensorFault */
    FALLA_DESBORDE, /* ControlOverrun: T_ctrl perdio 3 activaciones seguidas */
    FALLA_ULP,      /* UlpLost: el ULP dejo de publicar rondas o fallo su programa (P4b) */
    FALLA_BATERIA,  /* BatteryCritical (no aplica en la E2, D18) */
} falla_t;

/* ---------------------------------------------------------------------- */
/* Buzones y buffers                                                       */
/* ---------------------------------------------------------------------- */

/* mb_ctrl_cmd: T_supervisor -> T_nav. Modo, falla y (desde P6b) la
 * velocidad de teleoperacion, que vale vigencia_ms desde t_us. 32 B. */
typedef struct {
    uint8_t modo;  /* modo_t */
    uint8_t falla; /* falla_t */
    uint16_t reservado;
    uint32_t seq;  /* sube en cada cambio */
    int64_t t_us;
    float vx_m_s;
    float vy_m_s;
    float w_rad_s;
    uint32_t vigencia_ms; /* 0: sin velocidad */
} orden_ctrl_t;

/* mb_motor_test: T_supervisor -> T_ctrl (P4a, no estaba en la tabla 3.4).
 * Orden de prueba de motores del modo Calibracion. T_ctrl la aplica una sola
 * vez: desde que la ve hasta que se cumple la duracion, llega otra orden o se
 * sale del modo armado; despues nunca la retoma. Dos tipos: potencia fija por
 * motor (P4a) o velocidad de una rueda con su PID (escalon de P5a). 32 B. */
typedef enum {
    ORDEN_POTENCIA = 0, /* pct[] tal cual */
    ORDEN_VELOCIDAD,    /* PID de la rueda 'rueda' hacia consigna_rad_s */
    ORDEN_AUTOTUNE,     /* P5b: trayectoria de excitacion del banco en las tres
                           ruedas con sus PID; consigna_rad_s = escala (0,1..1)
                           y la salida entre -limite_pct y +limite_pct */
    ORDEN_NAV,          /* P6b (Teleop y Ruta): las tres ruedas con sus PID hacia
                           las consignas de T_nav (mb_wheel_sp); salida entre
                           -limite_pct y +limite_pct */
} tipo_orden_t;

typedef struct {
    float pct[3];         /* ORDEN_POTENCIA: potencia con signo de cada motor (R, L, B), ya limitada */
    uint32_t seq;         /* sube con cada orden */
    uint32_t duracion_ms; /* 0 = cancelar lo que haya */
    uint8_t tipo;         /* tipo_orden_t */
    uint8_t rueda;        /* ORDEN_VELOCIDAD: 0 = R, 1 = L, 2 = B */
    uint8_t prolongar;    /* ORDEN_NAV (P6a, teleop por la red): 1 = no es una orden
                             nueva; si hay una ORDEN_NAV activa, solo corre su fin a
                             duracion_ms desde ahora (sin reiniciar los PID); si no
                             hay ninguna, se descarta */
    uint8_t reservado;
    float consigna_rad_s; /* ORDEN_VELOCIDAD; 0 = cancelar, como pct en 0 */
    float limite_pct;     /* ORDEN_VELOCIDAD: la salida del PID queda entre 0 y
                             +limite (consigna positiva) o entre -limite y 0 */
} orden_motor_t;

/* mbuf_telemetry: T_nav -> T_telemetry. En P3b la pose va en cero: el
 * estimador llega con P6b. */
typedef struct {
    int64_t t_us;
    uint8_t modo;     /* modo_t */
    uint8_t falla;    /* falla_t */
    uint8_t fin_ruta; /* nav_fin_t de la ultima ruta (P6a) */
    uint8_t reservado;
    float pose[8]; /* x, y, theta, x_ref, y_ref, theta_ref y, desde el inicio de la ruta o
                      'nav cero', el rumbo de la IMU y el de las ruedas solas (m y rad; P6a) */
} trama_tel_t;

/* mb_wheel_sp: T_nav -> T_ctrl. 3 x rad/s, secuencia y marca de tiempo, 24 B. */
typedef struct {
    float w_rad_s[3];
    uint32_t seq;
    int64_t t_us;
} consigna_ruedas_t;

/* mb_wheel_state: T_ctrl -> T_nav. Velocidades de los ultimos 10 ms y estado del lazo. */
typedef struct {
    float w_rad_s[3];
    uint32_t estado;
    int64_t t_us;
} estado_ruedas_t;

/* mb_nav_status: T_nav -> T_supervisor. Pose, error de seguimiento, fin de ruta y salud. */
typedef struct {
    float pose[3];
    float error_m;
    uint8_t fin_ruta;       /* nav_fin_t de la ultima ruta (nav.h) */
    uint8_t estimador_sano; /* EKF sano, geometria valida y encoders al dia */
    uint16_t ruta_seq;      /* sube cada vez que T_nav empieza (o no puede empezar) una ruta */
    int64_t t_us;
} estado_nav_t;

/* mb_imu_cal: T_imu -> T_supervisor. Estado y desfases de calibracion del BNO055 (S2). */
typedef struct {
    uint8_t estado[4]; /* sistema, giroscopio, acelerometro, magnetometro (0..3) */
    int16_t desfases[11];
    uint16_t reservado;
    int64_t t_us;
} cal_imu_t;

/* q_storage: T_supervisor -> T_storage. Pedido de guardar un parametro en NVS. */
typedef struct {
    uint8_t clave; /* striker::ParamKey */
    uint8_t reservado[3];
    uint32_t version;
} pedido_nvs_t;

/* Este encabezado tambien lo incluyen archivos C++ (primitivas.cpp). */
#ifdef __cplusplus
#define MENSAJES_ASSERT(c, m) static_assert(c, m)
#else
#define MENSAJES_ASSERT(c, m) _Static_assert(c, m)
#endif
MENSAJES_ASSERT(sizeof(comando_t) <= 64, "comando_t: hasta 64 B (tabla 3.4)");
MENSAJES_ASSERT(sizeof(orden_ctrl_t) == 32, "orden_ctrl_t: 32 B (tabla 3.4)");
MENSAJES_ASSERT(sizeof(consigna_ruedas_t) == 24, "consigna_ruedas_t: 24 B (tabla 3.4)");
MENSAJES_ASSERT(sizeof(orden_motor_t) == 32, "orden_motor_t: 32 B");
