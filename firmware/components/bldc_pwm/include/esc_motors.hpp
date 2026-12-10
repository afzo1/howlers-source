// EscMotors: los tres ESC del robot detrás de striker::IMotors (capa 2).
//
// Adaptador C++ del driver canónico bldc_pwm: toma pines, grupos, modelo de
// pulsos, signos y límite de potencia de RobotConfig, convierte la orden en
// anchos con bldc_pwm.h y los escribe con el canal MCPWM de striker_hal.
//
// Quién llama qué:
//  - init(): una vez, al arrancar (T_ctrl, antes del gptimer).
//  - arm() y disarm(): T_supervisor, al entrar y salir de un modo armado.
//  - set() y stopAll(): T_ctrl, a 1 kHz; en IRAM y sin bloquear.
// disarm() escribe la parada desde el Core 0 y set() vuelve a mirar si sigue
// armado después de escribir: si los dos coinciden en el tiempo, lo último
// que queda en los comparadores es siempre la parada.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

#include "bldc_pwm.h"
#include "striker/actuators.hpp"
#include "striker/robot_config.hpp"
#include "striker_hal/esc_pwm.hpp"

namespace striker {

class EscMotors final : public IMotors {
public:
    explicit EscMotors(const RobotConfig& cfg) noexcept : cfg_(&cfg) {}

    /// Configura los tres canales con pulsos de parada. Unsupported si el robot
    /// es desconocido (no toca ningún pin); InvalidArgument si la configuración
    /// no sirve (revisa los 6 pines antes de crear nada).
    Status init() noexcept override;
    Status arm() noexcept override;
    void disarm() noexcept override;
    bool armed() const noexcept override { return armed_.load() != 0; }
    /// Satura cada orden a ±limits.max_duty_pct, aplica geometry.motor_sign y
    /// escribe los 3 canales. Desarmado: parada y NotReady.
    Status set(const MotorCommand& cmd) noexcept override;
    void stopAll() noexcept override;

    // Para la consola (no son parte de IMotors).
    bool ready() const noexcept { return ready_; }
    const hal::EscPwmChannel& channel(std::size_t i) const noexcept { return ch_[i]; }
    const bldc_modelo_t& model() const noexcept { return model_; }
    float maxDutyPct() const noexcept { return max_pct_; }

private:
    void writeStop() noexcept;

    const RobotConfig* cfg_;
    // Copias de lo que usa set(): en DRAM, no en la flash ni en la PSRAM.
    bldc_modelo_t model_{};
    float max_pct_{0.0f};
    PerWheel<float> sign_{};
    std::array<hal::EscPwmChannel, kNumWheels> ch_{};
    std::atomic<std::uint32_t> armed_{0};
    bool ready_{false};
};

}  // namespace striker
