// Tm151Imu: ver tm151_imu.hpp.
#include "tm151_imu.hpp"

#include <cmath>
#include <cstring>

#include "esp_cpu.h"
#include "esp_timer.h"

namespace striker {

namespace {

constexpr float kPi = 3.14159265358979f;
constexpr float kDosPi = 6.28318530718f;
constexpr float kRadPorGrado = kPi / 180.0f;
// Silencio, en tiempos de un byte, tras el que la UART entrega lo que tenga.
constexpr std::uint8_t kSilencioBytes = 3;
// Hueco máximo entre dos respuestas para calcular la velocidad de giro.
constexpr std::uint32_t kHuecoMaxUs = 100000;

float normalizarPi(float a)
{
    a = std::fmod(a + kPi, kDosPi);
    if (a < 0.0f) {
        a += kDosPi;
    }
    return a - kPi;  // [-pi, pi)
}

}  // namespace

Status Tm151Imu::init() noexcept
{
    if (ready_) {
        return Status::Ok;
    }
    hal::UartPortConfig u;
    u.port = cfg_.uart_port;
    u.tx_gpio = cfg_.tx_gpio;
    u.rx_gpio = cfg_.rx_gpio;
    u.baud = cfg_.baud;
    u.rx_buffer_bytes = 256;
    u.rx_full_threshold = TM151_LARGO_RPY;  // la interrupción llega con la respuesta entera
    u.rx_timeout_symbols = kSilencioBytes;
    Status s = uart_.open(u);
    if (s != Status::Ok) {
        return s;
    }
    tm151_armar_pedido_rpy(request_);
    ready_ = true;
    return Status::Ok;
}

Status Tm151Imu::read(ImuSample& out) noexcept
{
    Tm151Transaction t{};
    if (!ready_) {
        t.status = Status::NotReady;
        last_ = t;
        return t.status;
    }
    std::uint32_t c0 = esp_cpu_get_cycle_count();
    uart_.flushInput();
    t.request_sent = !mute_.load();
    t.t_request_us = esp_timer_get_time();
    if (t.request_sent && uart_.write(request_, sizeof(request_)) != Status::Ok) {
        t.status = Status::BusError;
        t.t_end_us = esp_timer_get_time();
        t.cpu_cycles = esp_cpu_get_cycle_count() - c0;
        last_ = t;
        return t.status;
    }
    std::uint32_t cpu = esp_cpu_get_cycle_count() - c0;
    const TimeUs plazo = t.t_request_us + static_cast<TimeUs>(cfg_.response_timeout_us);

    // Lee hasta tener una respuesta de angulos o hasta el plazo. La TM151
    // puede enviar tambien tramas por su cuenta: las que no son de angulos se
    // descartan y se sigue leyendo.
    std::size_t n = uart_.readUntil(rx_, TM151_LARGO_RPY, plazo);
    t.t_end_us = esp_timer_get_time();
    std::uint32_t c1 = esp_cpu_get_cycle_count();
    std::size_t total = n;
    std::size_t inicio = 0;
    std::size_t faltan = 0;
    tm151_rpy_t rpy{};
    tm151_resultado_t r = tm151_buscar_rpy(rx_, n, &rpy, &inicio, &faltan);
    tm151_resultado_t malo = TM151_OK;  // primera trama completa que no sirvio
    while (r != TM151_OK && n > 0) {
        std::size_t pedir;
        if (r == TM151_INCOMPLETA) {
            std::size_t parcial = n - inicio;  // se guarda el principio de la trama
            std::memmove(rx_, rx_ + inicio, parcial);
            n = parcial;
            pedir = faltan;
        } else {
            if ((r == TM151_CRC_MALO || r == TM151_OTRA_TRAMA) && malo == TM151_OK) {
                malo = r;
            }
            const bool aa = (rx_[n - 1] == TM151_CABECERA_1);  // puede empezar una trama
            n = aa ? 1 : 0;
            rx_[0] = TM151_CABECERA_1;
            pedir = TM151_LARGO_RPY - n;
        }
        if (n + pedir > sizeof(rx_)) {
            pedir = sizeof(rx_) - n;
        }
        cpu += esp_cpu_get_cycle_count() - c1;
        std::size_t m = uart_.readUntil(rx_ + n, pedir, plazo);
        t.t_end_us = esp_timer_get_time();
        c1 = esp_cpu_get_cycle_count();
        t.resynced = true;
        if (m == 0) {
            break;  // vencio el plazo
        }
        n += m;
        total += m;
        r = tm151_buscar_rpy(rx_, n, &rpy, &inicio, &faltan);
    }
    if (r != TM151_OK && r != TM151_INCOMPLETA && malo != TM151_OK) {
        r = malo;  // para el diagnostico: lo que llego en lugar de los angulos
    }

    t.bytes = static_cast<std::uint8_t>(total > 255 ? 255 : total);
    t.frame = r;
    if (r == TM151_OK && std::isfinite(rpy.rumbo_gr)) {
        t.status = Status::Ok;
        t.rpy = rpy;
        const float yaw = normalizarPi(rpy.rumbo_gr * kRadPorGrado);
        if (have_prev_) {
            const std::uint32_t dt_us = rpy.marca_us - prev_stamp_us_;  // el reloj de la IMU da la vuelta
            if (dt_us == 0) {
                t.repeated = true;  // la IMU todavía no tenía un dato nuevo
            } else if (dt_us <= kHuecoMaxUs) {
                yaw_rate_rad_s_ = normalizarPi(yaw - prev_yaw_rad_) * 1e6f / static_cast<float>(dt_us);
            } else {
                yaw_rate_rad_s_ = 0.0f;  // hueco largo: no se sabe
            }
        }
        if (!t.repeated) {
            prev_stamp_us_ = rpy.marca_us;
            prev_yaw_rad_ = yaw;
            have_prev_ = true;
        }
        out.yaw_rad = yaw;
        out.yaw_rate_rad_s = yaw_rate_rad_s_;
        out.ax_m_s2 = 0.0f;  // la respuesta de ángulos no las trae
        out.ay_m_s2 = 0.0f;
        out.calibration = 3;  // la TM151 no lo informa en esta respuesta
        out.t_us = t.t_end_us;
    } else if (total == 0 || r == TM151_INCOMPLETA) {
        t.status = Status::Timeout;
    } else {
        t.status = Status::BusError;  // CRC malo, otra trama, bytes sin cabecera o ángulo no finito
    }
    t.cpu_cycles = cpu + (esp_cpu_get_cycle_count() - c1);
    last_ = t;
    return t.status;
}

}  // namespace striker
