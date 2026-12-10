// Tm151Imu: ver tm151_imu.hpp.
#include "tm151_imu.hpp"

#include <cmath>

#include "esp_cpu.h"
#include "esp_timer.h"

namespace striker {

namespace {

constexpr float kGradosPorRad = 57.2957795f;
constexpr float kG = 9.80665f;           // m/s² por g
constexpr float kFiltroAcel = 0.1f;      // primer orden: ~0,1 s a 90 muestras por segundo
constexpr int kBloquesPorLectura = 8;    // 8 × 128 B: lo que cabe en el buffer del driver
// La interrupción de la UART entrega los bytes cada 32 o tras 3 bytes de
// silencio (entre una trama y otra): llegan al buffer con menos de 1 ms de atraso.
constexpr std::uint8_t kUmbralFifo = 32;
constexpr std::uint8_t kSilencioBytes = 3;
constexpr std::uint16_t kBufferDriver = 1024;  // ~150 ms del flujo de la TM151 (6,8 kB/s)

std::uint16_t sumarSat16(std::uint16_t a, std::size_t b)
{
    std::size_t s = a + b;
    return static_cast<std::uint16_t>(s > 0xFFFFu ? 0xFFFFu : s);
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
    u.rx_buffer_bytes = kBufferDriver;
    u.rx_full_threshold = kUmbralFifo;
    u.rx_timeout_symbols = kSilencioBytes;
    Status s = uart_.open(u);
    if (s != Status::Ok) {
        return s;
    }
    tm151_armar_pedido(request_, TM151_CMD_CRUDO);
    tm151_lector_iniciar(&reader_);
    ready_ = true;
    return Status::Ok;
}

void Tm151Imu::handleRaw(const tm151_crudo_t& c, TimeUs now, Tm151Read& r) noexcept
{
    if (have_raw_ && c.marca_us == prev_stamp_us_) {
        cnt_.repeated++;  // la respuesta a un pedido repite la última muestra
        return;
    }
    float dt_s = 0.0f;  // primera muestra o hueco: GyroHeading no integra
    if (have_raw_) {
        const std::uint32_t dt_us = c.marca_us - prev_stamp_us_;  // el reloj de la IMU da la vuelta cada ~71 min
        if (dt_us > 0x80000000u) {
            cnt_.restarts++;  // volvió atrás: la TM151 arrancó de nuevo
        } else if (dt_us > cfg_.max_gap_us) {
            cnt_.gaps++;
        } else {
            dt_s = static_cast<float>(dt_us) * 1e-6f;
            if (r.n_dt < Tm151Read::kMaxDt) {
                r.dt_us[r.n_dt++] = dt_us;
            }
        }
    }
    heading_.update(c.giro_rad_s[2], dt_s);

    bool acel_ok = true;
    for (float a : c.acel_g) {
        acel_ok = acel_ok && std::isfinite(a);
    }
    if (acel_ok) {
        for (int i = 0; i < 3; i++) {
            const float a = kAccelSign * c.acel_g[i];  // fuerza específica: +1 g en z, quieta
            acc_f_[i] = have_raw_ ? acc_f_[i] + kFiltroAcel * (a - acc_f_[i]) : a;
        }
        roll_deg_ = std::atan2(acc_f_[1], acc_f_[2]) * kGradosPorRad;
        pitch_deg_ = std::atan2(-acc_f_[0], std::sqrt(acc_f_[1] * acc_f_[1] + acc_f_[2] * acc_f_[2])) * kGradosPorRad;
    }

    prev_stamp_us_ = c.marca_us;
    have_raw_ = true;
    raw_ = c;
    last_raw_host_us_ = now;
    cnt_.raw++;
    if (r.raw < 0xFFu) {
        r.raw++;
    }
}

Status Tm151Imu::read(ImuSample& out) noexcept
{
    Tm151Read r{};
    if (!ready_) {
        r.status = Status::NotReady;
        last_ = r;
        return r.status;
    }
    const std::uint32_t c0 = esp_cpu_get_cycle_count();
    cnt_.reads++;
    const bool muda = mute_.load();
    if (muda) {
        cnt_.muted_reads++;
    }

    for (int k = 0; k < kBloquesPorLectura; k++) {
        const std::size_t n = uart_.readAvailable(rx_, sizeof(rx_));
        if (n == 0) {
            break;
        }
        r.bytes = sumarSat16(r.bytes, n);
        cnt_.bytes += static_cast<std::uint32_t>(n);
        if (muda) {
            continue;  // prueba: como si la IMU no enviara nada
        }
        for (std::size_t i = 0; i < n; i++) {
            tm151_trama_t t;
            if (!tm151_lector_byte(&reader_, rx_[i], &t)) {
                continue;
            }
            id_ = t.de_id;
            tm151_crudo_t c;
            tm151_estado_t s;
            if (tm151_leer_crudo(&t, &c)) {
                handleRaw(c, esp_timer_get_time(), r);
            } else if (tm151_leer_estado(&t, &s)) {
                status_ = s;
                have_status_ = true;
                cnt_.status++;
            } else if (t.cmd == TM151_CMD_RPY) {
                cnt_.rpy++;
            } else {
                cnt_.other++;
            }
        }
    }
    cnt_.crc_bad = reader_.crc_malo;
    cnt_.discarded = reader_.descartados;

    // Sin flujo de muestras crudas, se piden: una por llamada, a lo sumo cada request_after_us.
    const TimeUs now = esp_timer_get_time();
    if (!muda && now - last_raw_host_us_ > static_cast<TimeUs>(cfg_.request_after_us) &&
        now - last_request_us_ >= static_cast<TimeUs>(cfg_.request_after_us)) {
        if (uart_.write(request_, sizeof(request_)) == Status::Ok) {
            cnt_.requests++;
            r.request_sent = true;
        }
        last_request_us_ = now;
    }

    if (r.raw > 0) {
        const GyroHeading::State& h = heading_.state();
        out.yaw_rad = h.yaw_rad;
        out.yaw_rate_rad_s = h.rate_rad_s;
        out.ax_m_s2 = acc_f_[0] * kG;  // con el robot horizontal, la gravedad queda en z
        out.ay_m_s2 = acc_f_[1] * kG;
        out.calibration = h.bias_ok ? 3 : 0;  // 3 cuando ya se midió el sesgo del giroscopio
        out.t_us = last_raw_host_us_;
        r.status = Status::Ok;
    } else {
        r.status = Status::Timeout;
    }
    r.cpu_cycles = esp_cpu_get_cycle_count() - c0;
    last_ = r;
    return r.status;
}

}  // namespace striker
