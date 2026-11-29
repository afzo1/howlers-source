// striker_hal: puerto UART de un sensor. Ver uart_port.hpp.
#include "striker_hal/uart_port.hpp"

#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

namespace striker::hal {

namespace {
constexpr std::uint16_t kRxBufferMin = 256;  // el driver pide más que el FIFO (128 B)
}

bool uartPinAllowed(int gpio) noexcept
{
    if (gpio < 0 || gpio > 48) {
        return false;
    }
    if (gpio >= 22 && gpio <= 25) {
        return false;  // no existen en el ESP32-S3
    }
    if (gpio >= 26 && gpio <= 37) {
        return false;  // flash y PSRAM octal de la N16R8
    }
    switch (gpio) {
    case 0:
    case 3:
    case 45:
    case 46:  // de arranque
    case 19:
    case 20:  // USB
    case 43:
    case 44:  // consola (UART0)
        return false;
    default:
        return true;
    }
}

Status UartPort::open(const UartPortConfig& cfg) noexcept
{
    if (ready_) {
        return Status::InvalidArgument;  // ya abierto
    }
    if (cfg.port < 1 || cfg.port >= UART_NUM_MAX || cfg.baud == 0) {
        return Status::InvalidArgument;
    }
    if (!uartPinAllowed(cfg.tx_gpio) || !uartPinAllowed(cfg.rx_gpio) || cfg.tx_gpio == cfg.rx_gpio) {
        return Status::InvalidArgument;
    }
    const auto port = static_cast<uart_port_t>(cfg.port);
    const int rx_buffer = (cfg.rx_buffer_bytes < kRxBufferMin) ? kRxBufferMin : cfg.rx_buffer_bytes;
    // Sin buffer de salida ni cola de eventos. La interrupción queda en el
    // núcleo que llama.
    if (uart_driver_install(port, rx_buffer, 0, 0, nullptr, 0) != ESP_OK) {
        return Status::BusError;
    }
    uart_config_t ucfg = {};
    ucfg.baud_rate = static_cast<int>(cfg.baud);
    ucfg.data_bits = UART_DATA_8_BITS;
    ucfg.parity = UART_PARITY_DISABLE;
    ucfg.stop_bits = UART_STOP_BITS_1;
    ucfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    ucfg.source_clk = UART_SCLK_DEFAULT;
    bool ok = uart_param_config(port, &ucfg) == ESP_OK &&
              uart_set_pin(port, cfg.tx_gpio, cfg.rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK;
    if (ok && cfg.rx_full_threshold > 0) {
        ok = uart_set_rx_full_threshold(port, cfg.rx_full_threshold) == ESP_OK;
    }
    if (ok && cfg.rx_timeout_symbols > 0) {
        ok = uart_set_rx_timeout(port, cfg.rx_timeout_symbols) == ESP_OK;
    }
    if (!ok) {
        uart_driver_delete(port);
        return Status::BusError;
    }
    port_ = cfg.port;
    ready_ = true;
    return Status::Ok;
}

std::size_t UartPort::readAvailable(std::uint8_t* buf, std::size_t n) noexcept
{
    if (!ready_ || n == 0) {
        return 0;
    }
    int r = uart_read_bytes(static_cast<uart_port_t>(port_), buf, n, 0);  // 0 ticks: no espera
    return (r > 0) ? static_cast<std::size_t>(r) : 0;
}

void UartPort::flushInput() noexcept
{
    if (ready_) {
        uart_flush_input(static_cast<uart_port_t>(port_));
    }
}

Status UartPort::write(const std::uint8_t* data, std::size_t n) noexcept
{
    if (!ready_) {
        return Status::NotReady;
    }
    int escritos = uart_write_bytes(static_cast<uart_port_t>(port_), data, n);
    return (escritos == static_cast<int>(n)) ? Status::Ok : Status::BusError;
}

std::size_t UartPort::readUntil(std::uint8_t* buf, std::size_t n, TimeUs deadline_us) noexcept
{
    if (!ready_) {
        return 0;
    }
    std::size_t leidos = 0;
    while (leidos < n) {
        TimeUs falta_us = deadline_us - esp_timer_get_time();
        if (falta_us <= 0) {
            break;
        }
        // Redondeo hacia arriba: a lo sumo un tick después del plazo.
        TickType_t ticks = pdMS_TO_TICKS(static_cast<std::uint32_t>((falta_us + 999) / 1000));
        if (ticks == 0) {
            ticks = 1;
        }
        int r = uart_read_bytes(static_cast<uart_port_t>(port_), buf + leidos, n - leidos, ticks);
        if (r <= 0) {
            break;  // venció la espera (0) o error (-1)
        }
        leidos += static_cast<std::size_t>(r);
    }
    return leidos;
}

}  // namespace striker::hal
