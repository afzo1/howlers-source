// Descripción del robot: pines, geometría y modelo del ESC (capa 1/2).
//
// Un solo binario sirve para Striker 1 y Striker 2: la variante se elige en
// menuconfig y al arrancar se usa su tabla (robot.cpp de striker_v3). Hasta
// saber qué robot es, ningún pin se configura como salida.
#pragma once

#include <cstdint>

#include "striker/types.hpp"

namespace striker {

enum class RobotVariant : std::uint8_t { Unknown, S1, S2 };
enum class ImuType : std::uint8_t { Tm151Uart, Bno055I2c };

inline constexpr std::int8_t kNoPin = -1;

struct EscPins {
    std::int8_t throttle_gpio{kNoPin};   ///< Pulso de acelerador.
    std::int8_t direction_gpio{kNoPin};  ///< Pulso de sentido.
    std::uint8_t mcpwm_group{0};         ///< Grupo del MCPWM (0 o 1), el del firmware original.
};

/// Modelo de pulsos del ESC, en microsegundos. Los valores de cada robot salen
/// de su firmware original.
struct EscPulseModel {
    std::uint16_t stop_us{};
    std::uint16_t full_us{};
    std::uint16_t dir_forward_us{};
    std::uint16_t dir_reverse_us{};
    std::uint16_t pwm_hz{50};
    /// Resolución del ancho del acelerador. Con 20 µs (milésimas de un
    /// periodo de 20 ms) se reproducen exactamente los pulsos de los firmwares
    /// originales y del banco de autotuning; con 1 µs se usa toda la resolución
    /// del MCPWM.
    std::uint16_t step_us{1};
};

struct I2cPins {
    std::int8_t sda{kNoPin};
    std::int8_t scl{kNoPin};
};

struct UartPins {
    std::int8_t tx{kNoPin};
    std::int8_t rx{kNoPin};
};

/// Geometría en unidades SI. Las cifras de los firmwares viejos eran
/// incoherentes entre sí; las de Striker 1 se midieron en el robot.
struct WheelGeometry {
    float wheel_radius_m{};
    float base_radius_m{};             ///< Del centro del robot al punto de contacto.
    PerWheel<float> wheel_angle_rad{}; ///< Posición angular de cada rueda.
    float gear_ratio{1.0f};            ///< Vueltas del eje con encoder por vuelta de rueda.
    /// −1 invierte la orden de ese ESC (montaje del motor); lo aplica EscMotors.
    PerWheel<std::int8_t> motor_sign{{1, 1, 1}};
    /// +1 si el ángulo del encoder sube con la orden + (ya con motor_sign); lo
    /// usa EncoderVelocity junto con gear_ratio.
    PerWheel<std::int8_t> encoder_sign{{1, 1, 1}};
    /// +1 si la rueda, girando con su velocidad + (la de su PID),
    /// empuja el robot en sentido antihorario visto desde arriba; lo usa solo
    /// la cinemática (OmniKinematics).
    PerWheel<std::int8_t> drive_sign{{1, 1, 1}};
};

/// Salida analógica de un AS5600: tensión, en mV del ADC calibrado, que
/// corresponde a 0 grados y a una vuelta completa. En el modo 10–90 % con
/// 3,3 V son ~330 y ~2970 mV; los de cada robot se miden con su motor girando.
struct EncoderRange {
    std::uint16_t mv_min{330};
    std::uint16_t mv_max{2970};
};

struct MotionLimits {
    float max_wheel_rad_s{};
    float max_body_m_s{};
    float max_body_rad_s{};
    float max_accel_m_s2{};
    float max_duty_pct{};  ///< Saturación de la orden al ESC.
};

/// Giro que el robot hace solo al trasladarse, porque sus ruedas
/// patinan: yaw_per_m_x·vx + yaw_per_m_y·vy, en rad/s, con vx y vy
/// del cuerpo en m/s. Las ruedas no lo ven y la IMU sí. La navegación lo resta
/// de la orden de giro (prealimentación); en cero, no compensa nada.
struct SlipYawModel {
    float yaw_per_m_x{};  ///< rad/m al avanzar
    float yaw_per_m_y{};  ///< rad/m al ir hacia la izquierda
};

struct RobotConfig {
    RobotVariant variant{RobotVariant::Unknown};
    PerWheel<EscPins> esc{};
    EscPulseModel esc_pulse{};
    PerWheel<std::uint8_t> encoder_adc1_channel{};  ///< Canal de ADC1, lo lee el ULP.
    PerWheel<EncoderRange> encoder_range{};         ///< Tensión de 0 y 360 grados.
    ImuType imu{ImuType::Bno055I2c};
    UartPins imu_uart{};
    I2cPins imu_i2c{};
    std::int8_t imu_reset_gpio{kNoPin};
    I2cPins range_i2c{};
    std::int8_t range_xshut_gpio{kNoPin};
    std::uint8_t battery_adc1_channel{};            ///< Canal de ADC1, lo lee el ULP.
    float battery_divider_ratio{};                  ///< V_batería / V_pin.
    WheelGeometry geometry{};
    MotionLimits limits{};
    SlipYawModel slip_yaw{};
};

}  // namespace striker
