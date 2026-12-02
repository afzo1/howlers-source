// Striker v3 - tabla de cada robot (BSP). Ver robot.hpp.
//
// Striker 1: valores del firmware original (firmware/apps/striker_v1/robot-mov,
// main/include/control_main.h y main/main.c) y del driver
// components/actuators/bldc_pwm/v1_striker1, probados en el robot con
// striker_hw_test el 2026-11-28. Única diferencia: el motor B. robot-mov lo
// pone en GPIO 45/0 (pines de arranque) y el robot lo tenía en GPIO 35/36,
// que en la placa N16R8 son de la PSRAM octal; el equipo lo pasó a GPIO 38/39.
#include "robot.hpp"

#include "sdkconfig.h"

using striker::ImuType;
using striker::RobotConfig;
using striker::RobotVariant;

#if CONFIG_STRIKER_ROBOT_S1

static_assert(CONFIG_STRIKER_MOTOR_MAX_PCT >= 5 && CONFIG_STRIKER_MOTOR_MAX_PCT <= 30,
              "limite de potencia fuera del rango de las pruebas del robot (5 a 30 %)");
static_assert(CONFIG_STRIKER_AUTOTUNE_MAX_PCT >= 10 && CONFIG_STRIKER_AUTOTUNE_MAX_PCT <= 80,
              "techo de potencia de Autotune fuera de rango (10 a 80 %)");

// Saturación de EscMotors: el mayor de los límites por modo. Cada orden se
// limita antes en T_ctrl a su propio límite: las pruebas de motor y los
// escalones a CONFIG_STRIKER_MOTOR_MAX_PCT (≤ 30 %) y el autotuning al que pide
// cada sesión, nunca por encima de CONFIG_STRIKER_AUTOTUNE_MAX_PCT (P5b).
constexpr int kTechoEsc = (CONFIG_STRIKER_AUTOTUNE_MAX_PCT > CONFIG_STRIKER_MOTOR_MAX_PCT)
                              ? CONFIG_STRIKER_AUTOTUNE_MAX_PCT
                              : CONFIG_STRIKER_MOTOR_MAX_PCT;

extern const RobotConfig kRobotElegido = {
    .variant = RobotVariant::S1,
    // Orden de ruedas del banco de autotuning: 0 = R, 1 = L, 2 = B.
    // control_main.h: PWM_GPIO_R/L y PWM_REV_GPIO_R/L; main.c: R y L en el
    // grupo 0 del MCPWM y B en el grupo 1.
    .esc = {{
        {.throttle_gpio = 20, .direction_gpio = 21, .mcpwm_group = 0},  // derecho (R)
        {.throttle_gpio = 47, .direction_gpio = 48, .mcpwm_group = 0},  // izquierdo (L)
        {.throttle_gpio = 38, .direction_gpio = 39, .mcpwm_group = 1},  // trasero (B), cable nuevo
    }},
    // bldc_pwm v1 con MIN_PWM_CAL = 35 y MAX_PWM_CAL = 120 milésimas de 20 ms:
    // acelerador 700 + 20 * floor(0,85 * P) µs; sentido 10 % y 90 % del mismo
    // mapeo (860 y 2220 µs). PWM_FREQ = 50 Hz.
    .esc_pulse = {.stop_us = 700,
                  .full_us = 2400,
                  .dir_forward_us = 860,
                  .dir_reverse_us = 2220,
                  .pwm_hz = 50,
                  .step_us = 20},
    // control_main.h: AS5600_OUT_GPIO_RIGHT/LEFT/BACK = GPIO 5, 6 y 7 (ADC1, canales 4, 5 y 6).
    .encoder_adc1_channel = {{4, 5, 6}},
    // Modo 10–90 %: mínimo y máximo de cada encoder con su motor girando,
    // medidos con striker_hw_test el 2026-11-28 (docs/striker_v3/pruebas/).
    .encoder_range = {{{.mv_min = 320, .mv_max = 2995},
                       {.mv_min = 320, .mv_max = 2995},
                       {.mv_min = 310, .mv_max = 3000}}},
    // control_main.h: TM151 por UART, TX 17 y RX 18 (a 115 200 baudios, como
    // striker_hw_test; robot-mov escribe 115600 por error de digitación).
    .imu = ImuType::Tm151Uart,
    .imu_uart = {.tx = 17, .rx = 18},
    // Sin sensor de distancia: robot-mov configura un VL53L1X en SDA 41 y
    // SCL 42, pero el robot no lo tiene (en la Fase 1 nadie respondió en ese
    // bus y el equipo lo confirmó). range_i2c queda sin pines.
    // Sin divisor de tensión: la batería no se mide (se revisa con el multímetro).
    // Geometría (P6b, D42 y D44), con x al frente e y a la izquierda. Medidas
    // en la guía 12: r = 2,75 cm (diámetro de 5,5 cm; el código del banco dice
    // 3,25 en bench_pid_autotuning/main/include/mov_calculation.h:14) y
    // L = 7,51 cm. R en −60°, L en +60° y B en 180°, como el banco
    // (main/mov_calculation.c:102-109), pero con drive_sign −1: con +1, como el
    // banco, 'vel 0 0 2 1200' hizo girar el robot en sentido horario (la IMU
    // midió −116°) y 'vel 0.2 0 0 3000' lo llevó hacia B. Cada motor mueve su
    // encoder con signo + hacia adelante (registro del 2026-11-28) y el encoder
    // va en el eje de la rueda (foto de la guía 12): gear_ratio 1.
    .geometry = {.wheel_radius_m = 0.0275f,
                 .base_radius_m = 0.0751f,
                 .wheel_angle_rad = {{-1.04719755f, 1.04719755f, 3.14159265f}},
                 .gear_ratio = 1.0f,
                 .motor_sign = {{1, 1, 1}},
                 .encoder_sign = {{1, 1, 1}},
                 .drive_sign = {{-1, -1, -1}}},
    // Ruedas hasta 12 rad/s (en el piso, a 75 %, no pasaron de 12–15 en la
    // guía 11): con r = 2,75 cm, unos 0,33 m/s por rueda. Cuerpo hasta 0,35 m/s
    // y 2 rad/s; rutas con 0,5 m/s².
    .limits = {.max_wheel_rad_s = 12.0f,
               .max_body_m_s = 0.35f,
               .max_body_rad_s = 2.0f,
               .max_accel_m_s2 = 0.5f,
               .max_duty_pct = static_cast<float>(kTechoEsc)},
    // Giro propio al trasladarse (guía 13, D49): con los 1534 tramos de 0,1 s
    // en movimiento de las corridas en el piso, el robot gira solo
    // 0,87·vx + 2,36·vy rad/s (B entrega la mitad de su velocidad al ir de lado;
    // docs/striker_v3/pruebas/2026-12-02_p6a_p6c_guia13.md). T_nav lo resta de
    // la orden; 'nav patinaje' lo cambia en RAM y 'nav patinaje 0 0' lo apaga.
    .slip_yaw = {.yaw_per_m_x = 0.87f, .yaw_per_m_y = 2.36f},
};

// Ganancias del PID de cada rueda del banco de autotuning
// (bench_pid_autotuning, main/include/control_main.h, PID_KP_R a PID_KD_B), en el
// orden del banco: 0 = R, 1 = L, 2 = B. Son para la forma discreta de pid_ext
// (striker_domain/pid_ext.hpp), con la medida filtrada como en el banco.
extern const striker::WheelGains kGananciasBanco = {
    .wheel = {{
        {.kp = 2.4658f, .ki = 0.0019f, .kd = 0.0019f},  // derecho (R)
        {.kp = 2.6909f, .ki = 0.0033f, .kd = 0.0021f},  // izquierdo (L)
        {.kp = 2.8562f, .ki = 0.0023f, .kd = 0.0034f},  // trasero (B)
    }},
    .version = 1,
    .source = 3,
};

// Ganancias con que arranca el PID: las del banco con menos acción integral
// (Ki y Kd por el mismo factor) y Kp 1,7 en R y L, probadas en el robot
// (docs/striker_v3/pruebas/2026-11-29_p5a_ajuste.md). B sigue con las del
// banco hasta que baje el rizado de su encoder. 'pid inicial' vuelve a estas y
// 'pid banco', a las del banco.
extern const striker::WheelGains kGananciasIniciales = {
    .wheel = {{
        {.kp = 1.7f, .ki = 0.00114f, .kd = 0.00114f},   // derecho (R): integral × 0,6
        {.kp = 1.7f, .ki = 0.00165f, .kd = 0.00105f},   // izquierdo (L): integral × 0,5
        {.kp = 2.8562f, .ki = 0.0023f, .kd = 0.0034f},  // trasero (B): las del banco
    }},
    .version = 1,
    .source = 0,
};

static const char* const kNombresMotor[3] = {"derecho (R)", "izquierdo (L)", "trasero (B)"};

const char* robot_nombre()
{
    return "Striker 1";
}

#else

// Ninguno: variant Unknown. EscMotors::init() no toca ningún pin.
extern const RobotConfig kRobotElegido = {};

// Sin robot no hay PID que correr (las órdenes se rechazan).
extern const striker::WheelGains kGananciasBanco = {};
extern const striker::WheelGains kGananciasIniciales = {};

static const char* const kNombresMotor[3] = {"motor 1", "motor 2", "motor 3"};

const char* robot_nombre()
{
    return "ninguno";
}

#endif

const char* robot_nombre_motor(int i)
{
    return (i >= 0 && i < 3) ? kNombresMotor[i] : "?";
}
