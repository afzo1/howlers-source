// Tm151Imu: la IMU TM151 de Striker 1 detrás de striker::ISensorIMU (capa 2).
//
// Cada read() es una transacción completa por la UART: descarta lo que haya
// llegado, envía el pedido de ángulos (13 B), espera la respuesta (25 B) y la
// decodifica con tm151_protocolo.h. Lee exactamente el largo de la respuesta:
// la lectura vuelve apenas llega el último byte, no al vencer la espera. La
// TM151 de Striker 1 también envía tramas por su cuenta: las que no son de
// ángulos se descartan y se sigue leyendo hasta la respuesta o el plazo.
//
// Quién llama qué:
//  - init(): una vez, desde app_main (Core 0): la interrupción de la UART
//    queda en el Core 0 (ver striker_hal/uart_port.hpp).
//  - read(): T_imu (Core 1), una vez por periodo. Bloquea hasta la respuesta
//    o hasta response_timeout_us.
//  - setMute(): T_supervisor, para simular una IMU que no responde.
//
// La respuesta de ángulos no trae velocidad de giro ni aceleraciones: la
// velocidad de giro sale de dos respuestas seguidas (con el reloj de la IMU)
// y las aceleraciones van en 0. El rumbo va con el sentido de la TM151; el
// sentido frente al robot se mide en el robot antes de usarlo en el EKF.
#pragma once

#include <atomic>
#include <cstdint>

#include "striker/sensors.hpp"
#include "striker_hal/uart_port.hpp"
#include "tm151_protocolo.h"

namespace striker {

struct Tm151Config {
    int uart_port{1};
    int tx_gpio{-1};                         ///< TX de la placa (va al RX de la IMU).
    int rx_gpio{-1};                         ///< RX de la placa (viene del TX de la IMU).
    std::uint32_t baud{115200};
    std::uint32_t response_timeout_us{8000}; ///< Espera máxima de la respuesta, desde el pedido.
};

/// Detalle de la última transacción, para medir y diagnosticar.
struct Tm151Transaction {
    Status status{Status::NotReady};      ///< Ok, Timeout (sin respuesta o incompleta) o BusError.
    tm151_resultado_t frame{TM151_SIN_CABECERA};
    bool request_sent{false};             ///< false si la IMU estaba muda (prueba).
    bool resynced{false};                 ///< Hizo falta leer más (cabecera corrida u otra trama antes).
    bool repeated{false};                 ///< Misma marca de tiempo que la respuesta anterior.
    std::uint8_t bytes{0};                ///< Bytes recibidos en total.
    TimeUs t_request_us{0};               ///< Justo antes de escribir el pedido.
    TimeUs t_end_us{0};                   ///< Respuesta completa, o fin de la espera.
    std::uint32_t cpu_cycles{0};          ///< Descartar, escribir y decodificar, sin la espera.
    tm151_rpy_t rpy{};                    ///< La respuesta, si status es Ok.
};

class Tm151Imu final : public ISensorIMU {
public:
    explicit Tm151Imu(const Tm151Config& cfg) noexcept : cfg_(cfg) {}

    /// Abre la UART. InvalidArgument si el puerto o los pines no sirven.
    Status init() noexcept override;

    /// Una transacción. Ok con una respuesta de ángulos válida; Timeout si no
    /// llegó nada o llegó incompleta; BusError con un CRC malo, otra trama o
    /// bytes sin cabecera.
    Status read(ImuSample& out) noexcept override;

    const char* name() const noexcept override { return "TM151"; }

    // Para medir y para la consola (no son parte de ISensorIMU).
    const Tm151Transaction& last() const noexcept { return last_; }
    const Tm151Config& config() const noexcept { return cfg_; }
    bool ready() const noexcept { return ready_; }
    /// Prueba: con mute, read() no envía el pedido y la espera vence.
    void setMute(bool mute) noexcept { mute_.store(mute); }
    bool mute() const noexcept { return mute_.load(); }

private:
    Tm151Config cfg_;
    hal::UartPort uart_;
    std::uint8_t request_[TM151_LARGO_PEDIDO]{};
    std::uint8_t rx_[2 * (TM151_CARGA_MAX + 5)]{};  // cabe la trama más larga del protocolo
    Tm151Transaction last_{};
    bool have_prev_{false};
    std::uint32_t prev_stamp_us_{0};
    float prev_yaw_rad_{0.0f};
    float yaw_rate_rad_s_{0.0f};
    std::atomic<bool> mute_{false};
    bool ready_{false};
};

}  // namespace striker
