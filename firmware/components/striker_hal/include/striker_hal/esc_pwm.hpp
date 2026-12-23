// striker_hal: canal del MCPWM para un ESC (capa 1).
//
// Un canal son dos salidas de pulsos sobre el mismo temporizador del MCPWM:
// acelerador y sentido. Cada periodo empieza con las dos salidas en alto y
// cada una baja al llegar a su comparador, así que el ancho de cada pulso es
// el valor de su comparador en microsegundos (1 tick = 1 µs).
//
// Seguridad:
//  - init() programa los anchos iniciales (los de parada) antes de conectar
//    los pines: desde el primer flanco, el ESC solo ve pulsos de parada.
//  - Los comparadores se actualizan en el evento TEZ (inicio del periodo):
//    nunca sale un pulso a medio cambiar, y acelerador y sentido cambian en
//    el mismo periodo.
//  - setPulses() escribe siempre los dos registros (no recuerda el último
//    valor para saltarse la escritura): así, si dos núcleos escriben a la vez,
//    gana la última escritura y no queda un valor viejo escondido.
#pragma once

#include <cstdint>

#include "driver/mcpwm_types.h"
#include "striker/types.hpp"

namespace striker::hal {

struct EscPwmConfig {
    int throttle_gpio{-1};          ///< Pin del pulso de acelerador.
    int direction_gpio{-1};         ///< Pin del pulso de sentido.
    int group{0};                   ///< Grupo del MCPWM (0 o 1).
    std::uint32_t pwm_hz{50};       ///< Frecuencia de los pulsos.
    std::uint16_t throttle_us{0};   ///< Ancho inicial del acelerador (el de parada).
    std::uint16_t direction_us{0};  ///< Ancho inicial del sentido (adelante).
};

/// true si el pin puede ser salida de un ESC en la YD-ESP32-S3 N16R8: existe
/// como salida y no es del bus de la flash y la PSRAM octal (GPIO 26 a 37) ni
/// de la consola (GPIO 43 y 44, UART0).
bool escPinAllowed(int gpio) noexcept;

class EscPwmChannel {
public:
    EscPwmChannel() = default;
    EscPwmChannel(const EscPwmChannel&) = delete;
    EscPwmChannel& operator=(const EscPwmChannel&) = delete;

    /// Crea temporizador, operador, comparadores y generadores, y arranca los
    /// pulsos. Se llama una vez, al arrancar (usa memoria dinámica del driver).
    Status init(const EscPwmConfig& cfg) noexcept;

    /// Nuevos anchos, en µs; se aplican desde el siguiente periodo. En IRAM y
    /// sin bloquear: la llama T_ctrl a 1 kHz. InvalidArgument si un ancho no
    /// cabe en el periodo (en ese caso no escribe nada).
    Status setPulses(std::uint16_t throttle_us, std::uint16_t direction_us) noexcept;

    bool ready() const noexcept { return ready_; }
    std::uint16_t throttleUs() const noexcept { return throttle_us_; }    ///< Último ancho escrito.
    std::uint16_t directionUs() const noexcept { return direction_us_; }  ///< Último ancho escrito.
    std::uint32_t periodUs() const noexcept { return period_us_; }

private:
    mcpwm_timer_handle_t timer_{nullptr};
    mcpwm_oper_handle_t oper_{nullptr};
    mcpwm_cmpr_handle_t cmp_throttle_{nullptr};
    mcpwm_cmpr_handle_t cmp_direction_{nullptr};
    mcpwm_gen_handle_t gen_throttle_{nullptr};
    mcpwm_gen_handle_t gen_direction_{nullptr};
    std::uint32_t period_us_{0};
    std::uint16_t throttle_us_{0};  // solo para mostrar en la consola
    std::uint16_t direction_us_{0};
    bool ready_{false};
};

}  // namespace striker::hal
