// Striker v3 - ángulo y velocidad de cada rueda (P4b). Ver encoder_velocity.hpp.
#include "striker_domain/encoder_velocity.hpp"

namespace striker {

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kDosPi = 2.0f * kPi;

}  // namespace

STRIKER_LAZO float EncoderVelocity::angleFromMv(std::uint16_t mv, const EncoderRange& r) noexcept
{
    const float lo = static_cast<float>(r.mv_min);
    const float span = static_cast<float>(r.mv_max) - lo;
    if (span <= 0.0f) {
        return 0.0f;
    }
    float a = (static_cast<float>(mv) - lo) * (kDosPi / span);
    if (a < 0.0f) {
        a = 0.0f;  // por debajo de 10 %: zona que el AS5600 no usa
    }
    if (a >= kDosPi) {
        a = 0.0f;  // por encima de 90 %: el mismo punto que 0 grados
    }
    return a;
}

EncoderVelocity::EncoderVelocity(const Config& c) noexcept : cfg_(c)
{
    for (std::size_t i = 0; i < kNumWheels; i++) {
        const float span = static_cast<float>(cfg_.range[i].mv_max) - static_cast<float>(cfg_.range[i].mv_min);
        scale_[i] = (span > 0.0f) ? (kDosPi / span) : 0.0f;
    }
    if (cfg_.gear_ratio <= 0.0f) {
        cfg_.gear_ratio = 1.0f;
    }
}

void EncoderVelocity::reset() noexcept
{
    for (std::size_t i = 0; i < kNumWheels; i++) {
        w_[i] = Wheel{};
        st_[i] = State{};
    }
}

STRIKER_LAZO void EncoderVelocity::update(const PerWheel<std::uint16_t>& mv, std::uint16_t invalid_mask,
                                          float dt_s) noexcept
{
    for (std::size_t i = 0; i < kNumWheels; i++) {
        Wheel& w = w_[i];
        State& s = st_[i];
        // Igual que angleFromMv(), con la escala ya calculada (sin dividir aquí).
        float a = (static_cast<float>(mv[i]) - static_cast<float>(cfg_.range[i].mv_min)) * scale_[i];
        if (a < 0.0f || a >= kDosPi) {
            a = 0.0f;
        }
        w.angle_rad = a;

        if ((invalid_mask & (1u << i)) != 0) {
            w.rejected++;
            s.pending_dt += dt_s;
            continue;
        }
        if (!s.has_prev) {
            s.prev_angle = a;
            s.pending_dt = 0.0f;
            s.has_prev = true;
            continue;
        }

        // Diferencia de ángulo llevada a (-π, π]: el paso de 359° a 0° es +1°.
        float d = a - s.prev_angle;
        if (d > kPi) {
            d -= kDosPi;
        } else if (d <= -kPi) {
            d += kDosPi;
        }
        const float dt = s.pending_dt + dt_s;

        if (d > cfg_.max_step_rad || d < -cfg_.max_step_rad || dt <= 0.0f) {
            // Salto imposible: lectura mala. Se ignora y su tiempo pasa a la
            // muestra siguiente; si se repite, el ángulo se resincroniza.
            w.rejected++;
            s.pending_dt = dt;
            if (++s.rejected_run >= cfg_.max_rejected) {
                s.prev_angle = a;
                s.pending_dt = 0.0f;
                s.rejected_run = 0;
                w.resyncs++;
            }
            continue;
        }

        s.prev_angle = a;
        s.pending_dt = 0.0f;
        s.rejected_run = 0;

        const float k = static_cast<float>(cfg_.sign[i]) / cfg_.gear_ratio;
        const float giro = d * k;  // giro de la rueda, con signo
        w.position_rad += giro;
        w.turn_rad += giro;  // |giro| ≤ max_step_rad < 2π: a lo sumo una vuelta por muestra
        if (w.turn_rad >= kDosPi) {
            w.turn_rad -= kDosPi;
            w.turns++;
        } else if (w.turn_rad < 0.0f) {
            w.turn_rad += kDosPi;
            w.turns--;
        }
        const float medida = giro / dt;
        w.velocity_rad_s = cfg_.beta * w.velocity_rad_s + (1.0f - cfg_.beta) * medida;
    }
}

}  // namespace striker
