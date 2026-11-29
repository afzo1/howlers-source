// Striker v3 - detector de atasco de una rueda (P5b). Ver stall_detector.hpp.
#include "striker_domain/stall_detector.hpp"

namespace striker {

STRIKER_LAZO_ATASCO void StallDetector::configure(const Config& config) noexcept
{
    cfg_ = config;
    reset();
}

STRIKER_LAZO_ATASCO void StallDetector::reset() noexcept
{
    cuenta_ = 0;
    libre_ = 0;
}

STRIKER_LAZO_ATASCO bool StallDetector::update(float u, float limite, float consigna, float medida) noexcept
{
    if (cuenta_ >= cfg_.tiempo_ms) {
        return true;  // ya avisó: se queda así hasta reset()
    }
    // En el sentido de la consigna y sin dividir.
    const float r = (consigna > 0.0f) ? consigna : -consigna;
    const float y = (consigna > 0.0f) ? medida : -medida;
    const float a = (u > 0.0f) ? u : -u;
    const bool atascada =
        r >= cfg_.consigna_min && a >= cfg_.fraccion_salida * limite && y < cfg_.fraccion_consigna * r;
    if (atascada) {
        cuenta_++;
        libre_ = 0;
    } else if (libre_ < cfg_.gracia_ms) {
        libre_++;
        if (libre_ >= cfg_.gracia_ms) {
            cuenta_ = 0;
        }
    }
    return cuenta_ >= cfg_.tiempo_ms;
}

}  // namespace striker
