// Striker v3 - trayectoria de excitación del autotuning (P5b, D38).
// Ver excitation_trajectory.hpp.
#include "striker_domain/excitation_trajectory.hpp"

namespace striker {

namespace {

constexpr float kPi = 3.14159265f;
constexpr float kDosPi = 6.28318531f;

// sen(x) sin libm (el lazo de T_ctrl no llama a la flash): reducción a
// [-π/2, π/2] y Taylor hasta x^11 (error menor que 6e-8 rad).
STRIKER_LAZO_TRAY inline float seno(float x)
{
    while (x > kPi) {
        x -= kDosPi;
    }
    while (x < -kPi) {
        x += kDosPi;
    }
    if (x > 0.5f * kPi) {
        x = kPi - x;
    } else if (x < -0.5f * kPi) {
        x = -kPi - x;
    }
    const float x2 = x * x;
    return x * (1.0f + x2 * (-1.0f / 6.0f +
                             x2 * (1.0f / 120.0f +
                                   x2 * (-1.0f / 5040.0f + x2 * (1.0f / 362880.0f + x2 * (-1.0f / 39916800.0f))))));
}

// Tramos del banco (movements[] de control_main.c), en ms de su reloj. El del
// círculo dura (360/360)·2π·20/5 s.
constexpr std::uint32_t kTramos = 4;
constexpr std::uint32_t kDuracionMs[kTramos] = {10000, 5000, 7000, 25133};
constexpr std::uint32_t kPasoTramo = 3;          // tres tareas, 1 ms cada una
constexpr std::uint32_t kPasoCirculo = 6;        // tres tareas, t += 0,002 s cada una
constexpr std::uint32_t kVueltaCirculoMs = 25133;  // t en que el banco reinicia el círculo
constexpr float kRadioCm = 20.0f;
constexpr float kVelCirculoCm = 5.0f;  // θ = (v / r)·t

// Cinemática del banco (cal_lin_to_ang_velocity): N / R / 5 con la reducción
// N = 16 y el radio R = 3,25 cm, y las ruedas a δ = 30°.
constexpr float kK = 16.0f / 3.25f / 5.0f;
constexpr float kSenD = 0.5f;
constexpr float kCosD = 0.8660254f;

}  // namespace

std::uint32_t ExcitationTrajectory::durationMs() noexcept
{
    std::uint32_t n = 0;
    for (std::uint32_t d : kDuracionMs) {
        n += (d + kPasoTramo - 1) / kPasoTramo;  // pasos mientras el reloj del tramo no llega a d
    }
    return n;
}

STRIKER_LAZO_TRAY void ExcitationTrajectory::reset(float scale) noexcept
{
    if (!(scale >= 0.1f)) {
        scale = 0.1f;  // también NaN
    } else if (scale > 1.0f) {
        scale = 1.0f;
    }
    scale_ = scale;
    elapsed_ms_ = 0;
    clock_ms_ = 0;
    circle_ms_ = 0;
    segment_ = 0;
}

STRIKER_LAZO_TRAY bool ExcitationTrajectory::step(PerWheel<float>& sp) noexcept
{
    // Como el banco: el tramo cambia al empezar la llamada que ve su reloj
    // cumplido, y esa misma llamada ya da la consigna del tramo siguiente.
    if (segment_ < kTramos && clock_ms_ >= kDuracionMs[segment_]) {
        ++segment_;
        clock_ms_ = 0;
        circle_ms_ = 0;
    }
    if (segment_ >= kTramos) {
        sp[0] = 0.0f;
        sp[1] = 0.0f;
        sp[2] = 0.0f;
        return false;
    }
    float vx = 0.0f;
    float vy = 0.0f;
    switch (segment_) {
    case 0:  // adelante, 12 cm/s, 90°: x = -12·sen 90°, y = -12·cos 90°
        vx = -12.0f;
        break;
    case 1:  // adelante, 10 cm/s, 0°
        vy = -10.0f;
        break;
    case 2:  // atrás, 20 cm/s, 0°
        vy = 20.0f;
        break;
    default: {  // círculo horario, radio 20 cm
        const float th = (kVelCirculoCm / kRadioCm) * (static_cast<float>(circle_ms_) * 0.001f);
        vx = -kRadioCm * seno(th);
        vy = kRadioCm * seno(th + 0.5f * kPi);  // coseno
        circle_ms_ += kPasoCirculo;
        if (circle_ms_ >= kVueltaCirculoMs) {
            circle_ms_ -= kVueltaCirculoMs;  // el banco vuelve a empezar la vuelta
        }
        break;
    }
    }
    clock_ms_ += kPasoTramo;
    ++elapsed_ms_;
    sp[0] = scale_ * kK * (-kSenD * vx + kCosD * vy);  // R: rueda 2 del banco
    sp[1] = scale_ * kK * (-kSenD * vx - kCosD * vy);  // L: rueda 0 del banco
    sp[2] = scale_ * kK * vx;                          // B: rueda 1 del banco
    return true;
}

}  // namespace striker
