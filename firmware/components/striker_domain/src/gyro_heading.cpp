// Striker v3 - rumbo por integración del giroscopio z. Ver gyro_heading.hpp.
#include "striker_domain/gyro_heading.hpp"

#include <cmath>

namespace striker {

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kDosPi = 6.28318530717959f;

float normalizarPi(float a) noexcept
{
    a = std::fmod(a + kPi, kDosPi);
    if (a < 0.0f) {
        a += kDosPi;
    }
    return a - kPi;  // [-pi, pi)
}

}  // namespace

void GyroHeading::reset() noexcept
{
    s_ = State{};
    have_prev_ = false;
    prev_rate_ = 0.0f;
    still_time_s_ = 0.0f;
    learn_sum_ = 0.0f;
    learn_time_s_ = 0.0f;
}

void GyroHeading::update(float gz_rad_s, float dt_s) noexcept
{
    s_.samples++;
    if (!std::isfinite(gz_rad_s)) {
        return;  // una lectura imposible no se usa
    }
    if (!have_prev_ || !(dt_s > 0.0f) || dt_s > c_.max_dt_s) {
        if (have_prev_) {
            s_.gaps++;
        }
        have_prev_ = true;
        still_time_s_ = 0.0f;
        s_.still = false;
        s_.rate_rad_s = gz_rad_s - s_.bias_rad_s;
        prev_rate_ = s_.rate_rad_s;
        return;
    }

    // ¿Quieto? gz cerca del sesgo durante still_time_s.
    const float umbral = s_.bias_ok ? c_.still_rate_rad_s : c_.still_rate_learn_rad_s;
    if (std::fabs(gz_rad_s - s_.bias_rad_s) < umbral) {
        still_time_s_ += dt_s;
    } else {
        still_time_s_ = 0.0f;
    }
    s_.still = still_time_s_ >= c_.still_time_s;

    if (s_.still) {
        if (!s_.bias_ok) {
            learn_sum_ += gz_rad_s * dt_s;
            learn_time_s_ += dt_s;
            s_.bias_rad_s = learn_sum_ / learn_time_s_;
            if (learn_time_s_ >= c_.bias_learn_s) {
                s_.bias_ok = true;
            }
        } else {
            float a = dt_s / c_.bias_tau_s;
            if (a > 1.0f) {
                a = 1.0f;
            }
            s_.bias_rad_s += a * (gz_rad_s - s_.bias_rad_s);
        }
    }

    const float rate = gz_rad_s - s_.bias_rad_s;
    s_.rate_rad_s = rate;
    if (!(c_.hold_when_still && s_.still)) {
        s_.yaw_rad = normalizarPi(s_.yaw_rad + 0.5f * (rate + prev_rate_) * dt_s);  // trapecios
    }
    prev_rate_ = rate;
}

}  // namespace striker
