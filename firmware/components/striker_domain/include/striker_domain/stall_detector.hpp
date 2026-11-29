// Striker v3 - detector de atasco de una rueda (P5b).
//
// Una rueda está atascada si, a la vez:
//   - la consigna pide al menos `consigna_min` (rad/s),
//   - la salida del PID está cerca del límite: |u| >= fraccion_salida · límite,
//   - la rueda va por debajo de fraccion_consigna · |consigna|, en el sentido de
//     la consigna (una rueda que gira al revés también cuenta).
// Cuenta los milisegundos en esa condición y avisa al llegar a `tiempo_ms`. El
// contador solo vuelve a cero después de `gracia_ms` seguidos sin la condición.
//
// Por qué así (guía 11, en el piso): la rueda L quedó bloqueada 2,4 s con la
// salida en el límite de 50 % y la regla anterior no cortó. Exigía la salida
// exactamente en el límite y volvía a cero con una sola muestra fuera: el ruido
// de la medida baja la salida del PID a 49,9 % a ratos y el contador nunca
// llegaba al tiempo. Con el 95 % del límite y la gracia, el mismo bloqueo corta
// al segundo (test/prueba_stall_detector.cpp, con los datos de esa prueba) y
// ninguna pasada en el soporte se acerca (máximo 336 ms de 1000 en la guía 10).
//
// No usa ESP-IDF. En el ESP32-S3, sus métodos quedan en IRAM: T_ctrl llama a
// update() cada 1 ms por rueda y a configure() al empezar cada orden.
#pragma once

#include <cstdint>

#if defined(ESP_PLATFORM)
#include "esp_attr.h"
#define STRIKER_LAZO_ATASCO IRAM_ATTR
#else
#define STRIKER_LAZO_ATASCO
#endif

namespace striker {

class StallDetector {
public:
    struct Config {
        std::uint32_t tiempo_ms = 1000;  ///< ms en la condición para avisar
        std::uint32_t gracia_ms = 50;    ///< ms seguidos sin la condición para volver a cero
        float fraccion_salida = 0.95f;   ///< |u| >= fraccion_salida · límite
        float fraccion_consigna = 0.2f;  ///< rueda por debajo de esta fracción de la consigna
        float consigna_min = 0.0f;       ///< rad/s: con consignas menores no se revisa
    };

    StallDetector() noexcept = default;
    explicit StallDetector(const Config& config) noexcept : cfg_(config) {}

    /// Cambia la configuración y borra la cuenta.
    void configure(const Config& config) noexcept;
    /// Borra la cuenta (al empezar cada orden).
    void reset() noexcept;
    /// Un paso de 1 ms. `u`: salida del PID en %; `limite`: el de esa salida (> 0);
    /// `consigna` y `medida` en rad/s. Devuelve true desde el ms en que se cumple
    /// `tiempo_ms` hasta el siguiente reset().
    bool update(float u, float limite, float consigna, float medida) noexcept;

    std::uint32_t count() const noexcept { return cuenta_; }
    bool tripped() const noexcept { return cuenta_ >= cfg_.tiempo_ms; }
    const Config& config() const noexcept { return cfg_; }

private:
    Config cfg_{};
    std::uint32_t cuenta_ = 0;  ///< ms en la condición
    std::uint32_t libre_ = 0;   ///< ms seguidos sin la condición
};

}  // namespace striker
