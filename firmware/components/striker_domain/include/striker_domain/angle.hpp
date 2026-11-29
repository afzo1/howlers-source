// Ángulos en float para la navegación (P6b): constantes y normalización.
#pragma once

#include <cmath>

namespace striker {

inline constexpr float kPiF = 3.14159265358979f;
inline constexpr float kDosPiF = 6.28318530717959f;

/// Lleva un ángulo al rango [-π, π). Sirve para cualquier magnitud.
inline float wrapPi(float a) noexcept
{
    if (a >= -kPiF && a < kPiF) {
        return a;
    }
    float r = std::fmod(a + kPiF, kDosPiF);
    if (r < 0.0f) {
        r += kDosPiF;
    }
    r -= kPiF;
    if (r >= kPiF) {  // redondeo de float
        r -= kDosPiF;
    }
    return r;
}

}  // namespace striker
