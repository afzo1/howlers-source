// Striker v3 - rumbo por integración del giroscopio z (P4c, D34).
//
// En Striker 1, el magnetómetro de la TM151 mide sobre todo el campo de los
// imanes de los motores, que gira con el robot, y el rumbo que calcula la IMU
// queda fijo. Por eso el rumbo sale de integrar el giro del eje z que la TM151
// envía sin procesar.
//
// El giroscopio tiene un sesgo (lo que mide estando quieto). Se estima solo
// con el robot quieto: si |gz - sesgo| se mantiene bajo un umbral durante
// still_time_s, el robot se considera quieto; el primer segundo quieto se
// promedia y después el sesgo sigue con un filtro lento. Mientras está quieto,
// el rumbo no cambia (con hold_when_still), así que en reposo no deriva. Un
// giro más lento que el umbral (1 grado/s) no se ve, pero el robot no gira así.
//
// Entrada: una muestra de gz (rad/s) con el tiempo desde la anterior, medido
// con el reloj de la IMU. Un tiempo no positivo o mayor que max_dt_s es un
// hueco (la IMU se reinició o se perdieron datos): esa muestra no se integra.
// Las muestras repetidas (misma marca de tiempo) las filtra quien llama.
//
// No usa ESP-IDF: se compila y se prueba en la PC (test/prueba_gyro_heading.cpp).
#pragma once

#include <cstdint>

namespace striker {

class GyroHeading {
public:
    struct Config {
        float still_rate_rad_s{0.01745f};       ///< umbral de quieto: 1 grado/s
        float still_rate_learn_rad_s{0.05236f}; ///< mientras no hay sesgo: 3 grados/s
        float still_time_s{0.5f};               ///< tiempo bajo el umbral para estar quieto
        float bias_learn_s{1.0f};               ///< primer sesgo: promedio de este tiempo quieto
        float bias_tau_s{5.0f};                 ///< después: filtro con esta constante de tiempo
        float max_dt_s{0.25f};                  ///< un tiempo mayor entre muestras es un hueco
        bool hold_when_still{true};             ///< quieto: el rumbo no cambia
    };

    struct State {
        float yaw_rad{};            ///< rumbo, en [-pi, pi)
        float rate_rad_s{};         ///< giro z sin el sesgo
        float bias_rad_s{};         ///< sesgo estimado
        bool bias_ok{};             ///< ya se midió el sesgo con el robot quieto
        bool still{};               ///< el robot está quieto
        std::uint32_t samples{};    ///< muestras recibidas
        std::uint32_t gaps{};       ///< huecos (no se integró a través de ellos)
    };

    explicit GyroHeading(const Config& c) noexcept : c_(c) {}
    GyroHeading() noexcept : GyroHeading(Config{}) {}

    /// Olvida todo: rumbo 0 y sesgo sin medir.
    void reset() noexcept;

    /// Una muestra. gz_rad_s: giro del eje z; dt_s: tiempo desde la anterior.
    void update(float gz_rad_s, float dt_s) noexcept;

    const State& state() const noexcept { return s_; }
    const Config& config() const noexcept { return c_; }

private:
    Config c_;
    State s_{};
    bool have_prev_{false};
    float prev_rate_{0.0f};
    float still_time_s_{0.0f};
    float learn_sum_{0.0f};   // integral de gz mientras se aprende el primer sesgo
    float learn_time_s_{0.0f};
};

}  // namespace striker
