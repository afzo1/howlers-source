// Striker v3 - ángulo y velocidad de cada rueda a partir de los AS5600 (P4b).
//
// Entrada, una vez por activación de T_ctrl (1 kHz): la tensión de cada encoder
// en mV (la última ronda del ULP) y el tiempo desde la muestra anterior, que
// mide el propio ULP con su contador de ciclos.
//
// Velocidad = diferencia de ángulo entre dos muestras ÷ tiempo entre ellas, con
// el filtro de primer orden del banco de autotuning: v = 0,99·v + 0,01·medida a
// 1 kHz (components/control/sensor_fusion/autotuning/sensor_fusion.c, que es el
// que enlaza bench_pid_autotuning). Así las ganancias del banco y los modelos
// entrenados con él siguen sirviendo: esa velocidad es la que el banco le da al
// PID (antes de su segundo filtro, que va en T_ctrl) y la que envía al servidor
// de autotuning. Hasta P4b se usaba β = 0,9, el de Striker 1 (v1_striker1), que
// en el robot dejó de 0,30 a 0,74 rad/s RMS en reposo (D35). Dos diferencias
// con el banco, ambas para robustez: el paso de 359° a 0° se desenvuelve en vez
// de descartarse, y un salto imposible (una lectura mala del ADC) se ignora y
// su tiempo se suma a la muestra siguiente. Con β = 0,99 la constante de tiempo
// es de unos 100 ms: para la odometría conviene la diferencia de position_rad.
//
// No usa ESP-IDF: se compila y se prueba en la PC (test/prueba_encoder_velocity.cpp).
// En el ESP32-S3, update() queda en IRAM (lo llama el lazo de T_ctrl).
#pragma once

#include <cstddef>
#include <cstdint>

#include "striker/robot_config.hpp"
#include "striker/types.hpp"

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define STRIKER_LAZO IRAM_ATTR
#else
#define STRIKER_LAZO
#endif

namespace striker {

class EncoderVelocity {
public:
    struct Config {
        PerWheel<EncoderRange> range{};        ///< mV de 0 y 360 grados de cada AS5600
        PerWheel<std::int8_t> sign{{1, 1, 1}}; ///< +1 si el ángulo sube con la rueda hacia adelante
        float gear_ratio{1.0f};                ///< vueltas del encoder por vuelta de rueda
        float beta{0.99f};                     ///< filtro: v = beta·v + (1 - beta)·medida (el del banco)
        float max_step_rad{0.5f};              ///< salto mayor entre dos muestras: lectura mala
        std::uint8_t max_rejected{5};          ///< rechazos seguidos antes de resincronizar
    };

    struct Wheel {
        float angle_rad{};      ///< ángulo del eje del encoder, [0, 2π), sin signo ni reducción
        float velocity_rad_s{}; ///< velocidad filtrada de la rueda, con signo
        float position_rad{};   ///< giro acumulado de la rueda desde el arranque, con signo
        /// La misma posición sin perder precisión (P6b): vueltas enteras más el giro
        /// dentro de la vuelta, en [0, 2π). En float, sumar giros de 0,01 rad a un
        /// position_rad de miles de rad redondea cada suma; turn_rad nunca crece.
        std::int32_t turns{};
        float turn_rad{};
        std::uint32_t rejected{};  ///< muestras descartadas (salto imposible o inválida)
        std::uint32_t resyncs{};   ///< veces que se resincronizó tras varios rechazos
    };

    explicit EncoderVelocity(const Config& c) noexcept;

    void reset() noexcept;

    /// Una muestra. mv: tensión de cada encoder; invalid_mask: bit i = lectura
    /// fallida del encoder i (no se usa); dt_s: tiempo desde la muestra anterior.
    void update(const PerWheel<std::uint16_t>& mv, std::uint16_t invalid_mask, float dt_s) noexcept;

    const Wheel& wheel(std::size_t i) const noexcept { return w_[i]; }
    const Config& config() const noexcept { return cfg_; }

    /// Ángulo del eje del encoder en [0, 2π) para una tensión (mV).
    static float angleFromMv(std::uint16_t mv, const EncoderRange& r) noexcept;

    /// Giro de la rueda entre dos lecturas de (turns, turn_rad): la parte entera es
    /// exacta, así que no depende de cuánto haya girado la rueda desde el arranque.
    static float turnsDelta(std::int32_t turns1, float rad1, std::int32_t turns0, float rad0) noexcept
    {
        return static_cast<float>(turns1 - turns0) * 6.28318530717959f + (rad1 - rad0);
    }

private:
    struct State {
        float prev_angle{};
        float pending_dt{};
        std::uint8_t rejected_run{};
        bool has_prev{};
    };

    Config cfg_;
    PerWheel<float> scale_{};  ///< rad por mV de cada encoder (se calcula una vez)
    PerWheel<Wheel> w_{};
    PerWheel<State> st_{};
};

}  // namespace striker
