// Striker v3 - PID de rueda pid_ext (P5a).
//
// Es la forma discreta de pid_ext del banco de autotuning
// (components/control/pid_lib/autotuning_rnn/pid_ext.c, pid_calc_discrete),
// la ecuación con la que se entrenó la red que da las ganancias (plan 5.1):
//
//   u(n) = [b0·e(n) + b1·e(n-1) + b2·e(n-2) - a1·u(n-1) - a2·u(n-2)] / a0
//   b0 = Kp(1 + βTs) + Ki·Ts(1 + βTs) + Kd·β    a0 = 1 + βTs
//   b1 = -Kp(2 + βTs) + Ki·Ts + 2Kd·β          a1 = -(2 + βTs)
//   b2 = Kp + Kd·β                             a2 = 1
//
// con β = 0,4 y Ts = el periodo en ms (1 a 1 kHz, como SAMPLE_TIME del banco),
// la salida saturada y la salida ya saturada guardada para el paso siguiente.
// Da los mismos bits que el banco en la PC (test/prueba_pid_ext.cpp). Dos
// diferencias, ninguna en el resultado: los cocientes b/a se calculan al
// cambiar las ganancias y no en cada paso, y reset() también borra u(n-2)
// (pid_reset_block del banco lo deja).
//
// No usa ESP-IDF. En el ESP32-S3, todos sus métodos quedan en IRAM: T_ctrl
// llama a update() cada 1 ms y a los demás al empezar cada escalón.
#pragma once

#include "striker/control.hpp"
#include "striker/types.hpp"

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define STRIKER_LAZO_PID IRAM_ATTR
#else
#define STRIKER_LAZO_PID
#endif

namespace striker {

class PidExt final : public IController {
public:
    static constexpr float kBeta = 0.4f;  ///< filtro del término derivativo, el del banco

    PidExt() noexcept { recompute(); }

    /// period_s > 0 (Ts = period_s en ms) y out_min < out_max. No borra la historia.
    Status configure(float period_s, float out_min, float out_max) noexcept override;

    /// Un paso: e = setpoint - measurement. Devuelve la salida saturada.
    float update(float setpoint, float measurement) noexcept override;

    void reset() noexcept override;

    /// Ganancias finitas y no negativas. No borra la historia.
    Status setGains(const PidGains& gains) noexcept override;

    const PidGains& gains() const noexcept { return g_; }
    float output() const noexcept { return u1_; }
    float error() const noexcept { return e1_; }
    float outMin() const noexcept { return out_min_; }
    float outMax() const noexcept { return out_max_; }

private:
    void recompute() noexcept;

    PidGains g_{};
    float ts_{1.0f};
    float out_min_{-80.0f};
    float out_max_{80.0f};
    float c0_{0.0f}, c1_{0.0f}, c2_{0.0f};  // b0/a0, b1/a0, b2/a0
    float d1_{0.0f}, d2_{0.0f};             // a1/a0, a2/a0
    float e1_{0.0f}, e2_{0.0f};             // e(n-1), e(n-2)
    float u1_{0.0f}, u2_{0.0f};             // u(n-1), u(n-2), ya saturadas
};

}  // namespace striker
