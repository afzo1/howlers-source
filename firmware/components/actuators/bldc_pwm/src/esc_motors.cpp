// EscMotors: los tres ESC del robot detrás de striker::IMotors.
#include "esc_motors.hpp"

#include "esp_attr.h"

namespace striker {

Status EscMotors::init() noexcept
{
    if (ready_) {
        return Status::Ok;
    }
    const RobotConfig& c = *cfg_;
    if (c.variant == RobotVariant::Unknown) {
        return Status::Unsupported;  // sin robot elegido: ningún pin se toca
    }
    const EscPulseModel& p = c.esc_pulse;
    if (p.pwm_hz == 0) {
        return Status::InvalidArgument;
    }
    const bldc_modelo_t modelo{p.stop_us, p.full_us, p.step_us, p.dir_forward_us, p.dir_reverse_us};
    if (!bldc_modelo_valido(&modelo, 1000000u / p.pwm_hz)) {
        return Status::InvalidArgument;
    }
    const float limite = c.limits.max_duty_pct;
    if (!(limite > 0.0f && limite <= 100.0f)) {
        return Status::InvalidArgument;
    }

    // Los 6 pines se revisan antes de crear nada (como striker_hw_test): si uno
    // no sirve o se repite, ningún motor queda configurado.
    int pines[2 * kNumWheels];
    for (std::size_t i = 0; i < kNumWheels; i++) {
        const EscPins& e = c.esc[i];
        const int signo = c.geometry.motor_sign[i];
        if (!hal::escPinAllowed(e.throttle_gpio) || !hal::escPinAllowed(e.direction_gpio) || e.mcpwm_group > 1 ||
            (signo != 1 && signo != -1)) {
            return Status::InvalidArgument;
        }
        pines[2 * i] = e.throttle_gpio;
        pines[2 * i + 1] = e.direction_gpio;
    }
    for (std::size_t i = 0; i < 2 * kNumWheels; i++) {
        for (std::size_t j = i + 1; j < 2 * kNumWheels; j++) {
            if (pines[i] == pines[j]) {
                return Status::InvalidArgument;
            }
        }
    }

    model_ = modelo;
    max_pct_ = limite;
    for (std::size_t i = 0; i < kNumWheels; i++) {
        sign_[i] = static_cast<float>(c.geometry.motor_sign[i]);
    }
    for (std::size_t i = 0; i < kNumWheels; i++) {
        hal::EscPwmConfig hc{};
        hc.throttle_gpio = c.esc[i].throttle_gpio;
        hc.direction_gpio = c.esc[i].direction_gpio;
        hc.group = c.esc[i].mcpwm_group;
        hc.pwm_hz = p.pwm_hz;
        hc.throttle_us = model_.parada_us;
        hc.direction_us = model_.adelante_us;
        const Status st = ch_[i].init(hc);
        if (st != Status::Ok) {
            // Los canales ya creados siguen con pulsos de parada; ready_ queda
            // en false y toda orden se rechaza.
            return st;
        }
    }
    ready_ = true;
    return Status::Ok;
}

Status EscMotors::arm() noexcept
{
    if (!ready_) {
        return Status::NotReady;
    }
    armed_.store(1);  // no mueve nada: solo deja pasar las órdenes de set()
    return Status::Ok;
}

void EscMotors::disarm() noexcept
{
    armed_.store(0);
    writeStop();
}

void IRAM_ATTR EscMotors::writeStop() noexcept
{
    if (!ready_) {
        return;
    }
    for (auto& ch : ch_) {
        ch.setPulses(model_.parada_us, model_.adelante_us);
    }
}

void IRAM_ATTR EscMotors::stopAll() noexcept
{
    writeStop();
}

Status IRAM_ATTR EscMotors::set(const MotorCommand& cmd) noexcept
{
    if (!ready_) {
        return Status::NotReady;
    }
    if (armed_.load() == 0) {
        writeStop();
        return Status::NotReady;
    }
    Status st = Status::Ok;
    for (std::size_t i = 0; i < kNumWheels; i++) {
        float pct = cmd.duty_pct[i] * sign_[i];
        if (__builtin_isnan(pct)) {
            pct = 0.0f;
        }
        if (pct > max_pct_) {
            pct = max_pct_;
        } else if (pct < -max_pct_) {
            pct = -max_pct_;
        }
        const bool atras = pct < 0.0f;
        const std::uint16_t acelerador = bldc_ancho_acelerador_us(&model_, atras ? -pct : pct);
        const std::uint16_t sentido = bldc_ancho_sentido_us(&model_, atras);
        if (ch_[i].setPulses(acelerador, sentido) != Status::Ok) {
            st = Status::Fault;
        }
    }
    // disarm() pudo llegar desde el Core 0 mientras se escribía: se vuelve a
    // mirar después de escribir, para que la última escritura sea la parada.
    if (armed_.load() == 0) {
        writeStop();
        return Status::NotReady;
    }
    return st;
}

}  // namespace striker
