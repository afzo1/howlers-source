// striker_hal: puerto UART de un sensor (capa 1).
//
// Envuelve el driver de UART de ESP-IDF para un sensor que responde a
// solicitudes o que envía datos por su cuenta (la TM151 de Striker 1 hace
// las dos cosas). Un solo dueño: lo usa una sola tarea (T_imu), así que no
// lleva mutex (Entrega 1, sección 3.5.1).
//
// Dónde corre la interrupción: ESP-IDF la instala en el núcleo que llama a
// open(). Striker v3 lo llama desde app_main (Core 0): así la interrupción de
// la UART no retrasa la activación de T_ctrl en el Core 1, y a T_imu solo le
// llega el aviso entre núcleos que la despierta.
//
// Para que una lectura termine apenas llega la respuesta, rx_full_threshold
// pide la interrupción cuando hay tantos bytes en el FIFO como trae una
// respuesta, y rx_timeout_symbols la pide tras ese silencio (en tiempos de un
// byte) si llegan menos.
#pragma once

#include <cstddef>
#include <cstdint>

#include "striker/types.hpp"

namespace striker::hal {

struct UartPortConfig {
    int port{1};                          ///< UART1 o UART2 (la UART0 es la consola).
    int tx_gpio{-1};                      ///< Pin por el que sale lo que envía la placa.
    int rx_gpio{-1};                      ///< Pin por el que llega lo que envía el sensor.
    std::uint32_t baud{115200};
    std::uint16_t rx_buffer_bytes{256};   ///< Buffer del driver; al menos 256.
    std::uint8_t rx_full_threshold{0};    ///< 0 = el de ESP-IDF (120 B).
    std::uint8_t rx_timeout_symbols{0};   ///< 0 = el de ESP-IDF (10 bytes de silencio).
};

/// true si el pin sirve para la UART de un sensor en la YD-ESP32-S3 N16R8:
/// existe y no es de la flash y la PSRAM octal (GPIO 26 a 37), de la consola
/// (43 y 44), del USB (19 y 20) ni de arranque (0, 3, 45 y 46).
bool uartPinAllowed(int gpio) noexcept;

class UartPort {
public:
    UartPort() = default;
    UartPort(const UartPort&) = delete;
    UartPort& operator=(const UartPort&) = delete;

    /// Instala el driver (8 bits, sin paridad, 1 bit de parada, sin control de
    /// flujo) y conecta los pines. Una vez, al arrancar: usa memoria dinámica
    /// del driver. InvalidArgument si el puerto o los pines no sirven.
    Status open(const UartPortConfig& cfg) noexcept;

    /// Descarta lo que haya llegado y no se haya leído.
    void flushInput() noexcept;

    /// Escribe n bytes. El driver va sin buffer de salida: si caben en el
    /// FIFO (128 B), vuelve enseguida y los bytes salen solos por el pin.
    Status write(const std::uint8_t* data, std::size_t n) noexcept;

    /// Lee hasta n bytes y vuelve apenas los tiene, o al llegar deadline_us
    /// (µs de esp_timer). Devuelve cuántos leyó. Bloquea a quien llama.
    std::size_t readUntil(std::uint8_t* buf, std::size_t n, TimeUs deadline_us) noexcept;

    /// Lee hasta n bytes de los que ya llegaron, sin esperar. Devuelve cuántos
    /// leyó (0 si no había). Para un sensor que envía datos por su cuenta.
    std::size_t readAvailable(std::uint8_t* buf, std::size_t n) noexcept;

    bool ready() const noexcept { return ready_; }
    int port() const noexcept { return port_; }

private:
    int port_{-1};
    bool ready_{false};
};

}  // namespace striker::hal
