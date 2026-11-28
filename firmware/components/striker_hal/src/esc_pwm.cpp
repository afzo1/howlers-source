// striker_hal: canal del MCPWM para un ESC.
//
// Misma secuencia que el driver probado en el robot con striker_hw_test
// (firmware/apps/striker_hw_test/main/esc.c, init_channel): un temporizador y
// un operador por motor, dos comparadores actualizados en TEZ y dos
// generadores (alto al empezar el periodo, bajo al llegar al comparador).
#include "striker_hal/esc_pwm.hpp"

#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_attr.h"

namespace striker::hal {

namespace {

constexpr std::uint32_t kResolucionHz = 1000000;  // 1 tick = 1 µs
constexpr std::uint32_t kHzMin = 20;               // periodo de 50 ms
constexpr std::uint32_t kHzMax = 500;              // periodo de 2 ms

// Alto al empezar cada periodo (contador en cero) y bajo al llegar al comparador.
esp_err_t configurarGenerador(mcpwm_gen_handle_t gen, mcpwm_cmpr_handle_t cmp)
{
    mcpwm_gen_timer_event_action_t al_empezar{};
    al_empezar.direction = MCPWM_TIMER_DIRECTION_UP;
    al_empezar.event = MCPWM_TIMER_EVENT_EMPTY;
    al_empezar.action = MCPWM_GEN_ACTION_HIGH;
    esp_err_t err = mcpwm_generator_set_action_on_timer_event(gen, al_empezar);
    if (err != ESP_OK) {
        return err;
    }
    mcpwm_gen_compare_event_action_t al_comparar{};
    al_comparar.direction = MCPWM_TIMER_DIRECTION_UP;
    al_comparar.comparator = cmp;
    al_comparar.action = MCPWM_GEN_ACTION_LOW;
    return mcpwm_generator_set_action_on_compare_event(gen, al_comparar);
}

Status aStatus(esp_err_t err)
{
    switch (err) {
    case ESP_OK:
        return Status::Ok;
    case ESP_ERR_INVALID_ARG:
        return Status::InvalidArgument;
    case ESP_ERR_NOT_FOUND:  // no quedan temporizadores u operadores libres en el grupo
    case ESP_ERR_NO_MEM:
        return Status::Fault;
    default:
        return Status::BusError;
    }
}

}  // namespace

bool escPinAllowed(int gpio) noexcept
{
    if (gpio < 0 || gpio >= GPIO_NUM_MAX || !GPIO_IS_VALID_OUTPUT_GPIO(gpio)) {
        return false;
    }
    if (gpio >= 26 && gpio <= 37) {
        return false;  // flash y PSRAM octal de la N16R8
    }
    return gpio != 43 && gpio != 44;  // UART0: consola por el conector COM
}

Status EscPwmChannel::init(const EscPwmConfig& cfg) noexcept
{
    if (ready_) {
        return Status::Ok;
    }
    if (!escPinAllowed(cfg.throttle_gpio) || !escPinAllowed(cfg.direction_gpio) ||
        cfg.throttle_gpio == cfg.direction_gpio || cfg.group < 0 || cfg.group > 1 || cfg.pwm_hz < kHzMin ||
        cfg.pwm_hz > kHzMax) {
        return Status::InvalidArgument;
    }
    const std::uint32_t periodo = kResolucionHz / cfg.pwm_hz;
    if (cfg.throttle_us >= periodo || cfg.direction_us >= periodo) {
        return Status::InvalidArgument;
    }

    mcpwm_timer_config_t tcfg{};
    tcfg.group_id = cfg.group;
    tcfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
    tcfg.resolution_hz = kResolucionHz;
    tcfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
    tcfg.period_ticks = periodo;
    esp_err_t err = mcpwm_new_timer(&tcfg, &timer_);
    if (err != ESP_OK) {
        return aStatus(err);
    }

    mcpwm_operator_config_t ocfg{};
    ocfg.group_id = cfg.group;
    if ((err = mcpwm_new_operator(&ocfg, &oper_)) != ESP_OK ||
        (err = mcpwm_operator_connect_timer(oper_, timer_)) != ESP_OK) {
        return aStatus(err);
    }

    mcpwm_comparator_config_t ccfg{};
    ccfg.flags.update_cmp_on_tez = true;
    if ((err = mcpwm_new_comparator(oper_, &ccfg, &cmp_throttle_)) != ESP_OK ||
        (err = mcpwm_new_comparator(oper_, &ccfg, &cmp_direction_)) != ESP_OK) {
        return aStatus(err);
    }

    // Anchos de parada antes de conectar los pines: el primer pulso ya es de parada.
    if ((err = mcpwm_comparator_set_compare_value(cmp_throttle_, cfg.throttle_us)) != ESP_OK ||
        (err = mcpwm_comparator_set_compare_value(cmp_direction_, cfg.direction_us)) != ESP_OK) {
        return aStatus(err);
    }

    // Desde aquí los pines son salidas. Hasta que el temporizador arranca quedan
    // en bajo (sin pulsos), que el ESC trata como falta de señal: parado.
    mcpwm_generator_config_t gcfg{};
    gcfg.gen_gpio_num = cfg.throttle_gpio;
    if ((err = mcpwm_new_generator(oper_, &gcfg, &gen_throttle_)) != ESP_OK) {
        return aStatus(err);
    }
    gcfg.gen_gpio_num = cfg.direction_gpio;
    if ((err = mcpwm_new_generator(oper_, &gcfg, &gen_direction_)) != ESP_OK ||
        (err = configurarGenerador(gen_throttle_, cmp_throttle_)) != ESP_OK ||
        (err = configurarGenerador(gen_direction_, cmp_direction_)) != ESP_OK) {
        return aStatus(err);
    }

    if ((err = mcpwm_timer_enable(timer_)) != ESP_OK ||
        (err = mcpwm_timer_start_stop(timer_, MCPWM_TIMER_START_NO_STOP)) != ESP_OK) {
        return aStatus(err);
    }
    period_us_ = periodo;
    throttle_us_ = cfg.throttle_us;
    direction_us_ = cfg.direction_us;
    ready_ = true;
    return Status::Ok;
}

// mcpwm_comparator_set_compare_value() está en IRAM con
// CONFIG_MCPWM_CTRL_FUNC_IN_IRAM=y (sdkconfig.defaults de striker_v3).
Status IRAM_ATTR EscPwmChannel::setPulses(std::uint16_t throttle_us, std::uint16_t direction_us) noexcept
{
    if (!ready_) {
        return Status::NotReady;
    }
    if (throttle_us >= period_us_ || direction_us >= period_us_) {
        return Status::InvalidArgument;
    }
    // Primero el sentido y después el acelerador, como striker_hw_test. Los dos
    // se cargan juntos en el siguiente TEZ.
    const bool ok_sentido = mcpwm_comparator_set_compare_value(cmp_direction_, direction_us) == ESP_OK;
    const bool ok_acelerador = mcpwm_comparator_set_compare_value(cmp_throttle_, throttle_us) == ESP_OK;
    direction_us_ = direction_us;
    throttle_us_ = throttle_us;
    return (ok_sentido && ok_acelerador) ? Status::Ok : Status::Fault;
}

}  // namespace striker::hal
