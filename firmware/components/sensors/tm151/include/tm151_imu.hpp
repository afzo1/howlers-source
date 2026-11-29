// Tm151Imu: la IMU TM151 de Striker 1 detrás de striker::ISensorIMU (capa 2).
//
// La TM151 de Striker 1 envía por su cuenta ~90 tramas crudas (giroscopio,
// acelerómetro y magnetómetro) y ~90 de estado por segundo. Cada read() lee
// sin esperar lo que llegó desde la llamada anterior, lo pasa por el lector de
// tramas (tm151_protocolo.h) y, con cada muestra cruda nueva:
//  - integra el giro del eje z con GyroHeading (striker_domain): el rumbo no
//    sale del filtro de la TM151, porque en el robot su magnetómetro mide el
//    campo de los imanes de los motores y ese rumbo queda fijo (D34);
//  - filtra el acelerómetro: alabeo y cabeceo, y las aceleraciones en x e y
//    (con el robot horizontal, la gravedad queda en z). La TM151 da la
//    aceleración con el signo de la gravedad: quieta, marca −1 g en z aunque
//    su eje z apunte hacia arriba (en el robot, el rumbo crece en sentido
//    antihorario visto desde arriba y su propio alabeo da 0). Se invierte
//    (kAccelSign) para tener la fuerza específica: +1 g en z.
// Si no llegan muestras crudas en request_after_us, pide una por llamada: así
// también sirve una TM151 que solo responde a pedidos.
//
// Quién llama qué:
//  - init(): una vez, desde app_main (Core 0): la interrupción de la UART
//    queda en el Core 0 (ver striker_hal/uart_port.hpp).
//  - read(): T_imu (Core 1), una vez por periodo. No bloquea.
//  - setMute(): T_supervisor, para simular una IMU que no envía nada.
//
// El rumbo va con el sentido del eje z de la TM151; el sentido frente al robot
// se mide en el robot antes de usarlo en el EKF.
#pragma once

#include <atomic>
#include <cstdint>

#include "striker/sensors.hpp"
#include "striker_domain/gyro_heading.hpp"
#include "striker_hal/uart_port.hpp"
#include "tm151_protocolo.h"

namespace striker {

struct Tm151Config {
    int uart_port{1};
    int tx_gpio{-1};                       ///< TX de la placa (va al RX de la IMU).
    int rx_gpio{-1};                       ///< RX de la placa (viene del TX de la IMU).
    std::uint32_t baud{115200};
    std::uint32_t request_after_us{50000}; ///< sin muestras crudas este tiempo: se piden
    std::uint32_t max_gap_us{250000};      ///< más tiempo entre dos muestras: hueco, no se integra
};

/// Contadores desde init().
struct Tm151Counters {
    std::uint32_t reads{0};        ///< llamadas a read()
    std::uint32_t bytes{0};        ///< bytes recibidos
    std::uint32_t raw{0};          ///< muestras crudas nuevas
    std::uint32_t status{0};       ///< tramas de estado
    std::uint32_t rpy{0};          ///< tramas de ángulos (no se usan)
    std::uint32_t other{0};        ///< tramas válidas de otros tipos
    std::uint32_t crc_bad{0};      ///< tramas con CRC malo
    std::uint32_t discarded{0};    ///< bytes fuera de una trama válida
    std::uint32_t repeated{0};     ///< muestra cruda con la marca de tiempo de la anterior
    std::uint32_t gaps{0};         ///< huecos de más de max_gap_us entre muestras
    std::uint32_t restarts{0};     ///< el reloj de la IMU volvió atrás: la TM151 se reinició
    std::uint32_t requests{0};     ///< pedidos enviados porque no llegaban muestras
    std::uint32_t muted_reads{0};  ///< llamadas con la IMU simulada muda
};

/// La última llamada a read(), para medir.
struct Tm151Read {
    static constexpr int kMaxDt = 8;
    Status status{Status::NotReady};  ///< Ok si hubo al menos una muestra cruda nueva; si no, Timeout.
    std::uint16_t bytes{0};           ///< bytes leídos en esta llamada
    std::uint8_t raw{0};              ///< muestras crudas nuevas
    std::uint8_t n_dt{0};
    std::uint32_t dt_us[kMaxDt]{};    ///< tiempo entre muestras crudas (reloj de la IMU)
    std::uint32_t cpu_cycles{0};      ///< toda la llamada (no hay esperas)
    bool request_sent{false};
};

class Tm151Imu final : public ISensorIMU {
public:
    /// Signo para pasar la aceleración de la TM151 a fuerza específica.
    static constexpr float kAccelSign = -1.0f;

    explicit Tm151Imu(const Tm151Config& cfg) noexcept : cfg_(cfg) {}

    /// Abre la UART. InvalidArgument si el puerto o los pines no sirven.
    Status init() noexcept override;

    /// Lee lo que llegó, sin esperar. Ok si hubo al menos una muestra cruda
    /// nueva (out queda con el estado tras la última); Timeout si no.
    Status read(ImuSample& out) noexcept override;

    const char* name() const noexcept override { return "TM151"; }

    // Para medir y para la consola (no son parte de ISensorIMU).
    const Tm151Read& last() const noexcept { return last_; }
    const Tm151Counters& counters() const noexcept { return cnt_; }
    const tm151_crudo_t& raw() const noexcept { return raw_; }
    bool haveRaw() const noexcept { return have_raw_; }
    const tm151_estado_t& statusFrame() const noexcept { return status_; }
    bool haveStatus() const noexcept { return have_status_; }
    const GyroHeading::State& heading() const noexcept { return heading_.state(); }
    float rollDeg() const noexcept { return roll_deg_; }
    float pitchDeg() const noexcept { return pitch_deg_; }
    std::uint16_t imuId() const noexcept { return id_; }
    const Tm151Config& config() const noexcept { return cfg_; }
    bool ready() const noexcept { return ready_; }
    /// Prueba: con mute, read() descarta todo lo que llega y no pide nada.
    void setMute(bool mute) noexcept { mute_.store(mute); }
    bool mute() const noexcept { return mute_.load(); }

private:
    void handleRaw(const tm151_crudo_t& c, TimeUs now, Tm151Read& r) noexcept;

    Tm151Config cfg_;
    hal::UartPort uart_;
    tm151_lector_t reader_{};
    std::uint8_t request_[TM151_LARGO_PEDIDO]{};
    std::uint8_t rx_[128]{};
    GyroHeading heading_{};
    Tm151Read last_{};
    Tm151Counters cnt_{};
    tm151_crudo_t raw_{};
    tm151_estado_t status_{};
    bool have_raw_{false};
    bool have_status_{false};
    std::uint32_t prev_stamp_us_{0};
    TimeUs last_raw_host_us_{0};
    TimeUs last_request_us_{0};
    float acc_f_[3]{0.0f, 0.0f, 1.0f};
    float roll_deg_{0.0f};
    float pitch_deg_{0.0f};
    std::uint16_t id_{0};
    std::atomic<bool> mute_{false};
    bool ready_{false};
};

}  // namespace striker
