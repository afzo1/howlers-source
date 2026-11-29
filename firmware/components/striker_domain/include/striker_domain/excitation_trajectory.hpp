// Striker v3 - trayectoria de excitación del autotuning (P5b, D38).
//
// Es la del banco de autotuning (bench_pid_autotuning, control_main.c,
// movements[]): cuatro tramos en velocidad del cuerpo (cm/s), que la
// cinemática del banco (mov_calculation.c, cal_lin_to_ang_velocity) pasa a
// consignas de rueda en rad/s, en el orden del banco: 0 = R, 1 = L, 2 = B.
//   1. Recto hacia adelante a 12 cm/s con ángulo de 90°: (vx, vy) = (-12, 0).
//   2. Recto hacia adelante a 10 cm/s con ángulo de 0°: (0, -10).
//   3. Recto hacia atrás a 20 cm/s con ángulo de 0°: (0, +20).
//   4. Círculo horario de radio 20 cm: (-20·sen θ, 20·cos θ).
//
// En el banco, las tres tareas de control (una por rueda) llaman a
// multiple_movements() cada ms y cada llamada adelanta el reloj de la
// trayectoria 1 ms (y 2 ms el del círculo). Por eso los tramos duran un tercio
// de lo nominal (10, 5, 7 y 25,13 s → 3,33, 1,67, 2,33 y 8,38 s) y el círculo
// gira a 1,5 rad/s, dos vueltas. Así son los datos con que se entrenó la red,
// y así los reproduce esta clase con una sola llamada por ms: 15,71 s en total.
// La prueba en la PC (test/prueba_excitation_trajectory.cpp) la compara con
// mov_calculation.c del banco, compilado tal cual y llamado tres veces por ms.
//
// La escala (0,1 a 1) multiplica las consignas: con 1, llegan a 17 rad/s en los
// tramos rectos y a 19,7 rad/s en el círculo.
//
// No usa ESP-IDF: se compila y se prueba en la PC. En el ESP32-S3, reset() y
// step() quedan en IRAM (los llama el lazo de T_ctrl) y no usan libm: el seno
// y el coseno del círculo salen de un polinomio.
#pragma once

#include <cstdint>

#include "striker/types.hpp"

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define STRIKER_LAZO_TRAY IRAM_ATTR
#else
#define STRIKER_LAZO_TRAY
#endif

namespace striker {

class ExcitationTrajectory {
public:
    /// Duración de la trayectoria, en pasos de 1 ms.
    static std::uint32_t durationMs() noexcept;

    /// Vuelve al principio con la escala dada (se acota a 0,1..1).
    void reset(float scale) noexcept;

    /// Un paso de 1 ms: escribe las consignas de R, L y B (rad/s). Devuelve
    /// true mientras sigue; al terminar, las consignas quedan en cero.
    bool step(PerWheel<float>& setpoint_rad_s) noexcept;

    std::uint32_t elapsedMs() const noexcept { return elapsed_ms_; }
    std::uint8_t segment() const noexcept { return segment_; }  ///< 0..3; 4 = terminó
    float scale() const noexcept { return scale_; }

private:
    float scale_{0.0f};
    std::uint32_t elapsed_ms_{0};
    std::uint32_t clock_ms_{0};   ///< reloj del tramo, en ms del banco (avanza 3 por paso)
    std::uint32_t circle_ms_{0};  ///< reloj del círculo, en ms del banco (avanza 6 por paso)
    std::uint8_t segment_{4};
};

}  // namespace striker
