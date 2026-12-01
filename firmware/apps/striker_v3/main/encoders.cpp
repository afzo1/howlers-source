// Striker v3 - encoders y vigilante del ULP para el código en C (P4b). Ver encoders.h.
//
// Raíz de composición de los encoders: arranca el ULP con los canales del
// robot elegido (robot.cpp) y usa el estimador de striker_domain por su tipo
// concreto, así que lo que llama T_ctrl es directo y queda en IRAM.
#include "encoders.h"

#include <cstring>

#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "striker_domain/encoder_velocity.hpp"

#include "mensajes.h"
#include "primitivas.h"
#include "robot.hpp"
#include "supervisor.h"

extern "C" {
extern const std::uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const std::uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");
}

namespace {

constexpr float kDosPi = 6.28318530718f;
constexpr std::uint32_t kRondaUs = 250;     // sección 4.8.3 del informe
constexpr std::uint32_t kAvisoMs = 60;      // vigilante: aviso (4.8.6)
constexpr std::uint32_t kReinicioMs = 100;  // vigilante: reinicio sin confirmación
constexpr std::uint32_t kSinRondaMs = 2;    // UlpLost (sección 3.10)
constexpr std::uint32_t kPeriodoEstadoMs = 10;  // mb_wheel_state, cada 10 ms

striker::EncoderVelocity::Config configDelRobot()
{
    striker::EncoderVelocity::Config c;
    c.range = kRobotElegido.encoder_range;
    c.sign = kRobotElegido.geometry.encoder_sign;
    c.gear_ratio = kRobotElegido.geometry.gear_ratio;
    return c;
}

striker::EncoderVelocity s_est{configDelRobot()};
bool s_hay = false;
bool s_inicio_ok = true;
const char* s_error = "";
ulp_enc_previo_t s_previo{};

// Estado de T_ctrl (solo esta tarea lo toca).
ulp_enc_muestra_t s_ultima{};
bool s_hay_ultima = false;
std::uint32_t s_sin_ronda_ms = 0;
std::uint32_t s_ronda_vista = 0;  // contador de rondas del ULP en la activacion anterior
bool s_hay_ronda = false;
std::uint32_t s_cuenta_estado = 0;

// Medida de la orden de prueba en curso (solo T_ctrl).
struct MedidaEnCurso {
    std::uint32_t seq;
    std::uint32_t t_cola_ms;  // desde aquí se mide la velocidad media
    bool en_cola;
    float pos_ini[ENC_N];
    float pos_cola[ENC_N];
    // Ciclos del ULP de la muestra con que empieza la cola. Antes se sumaba el
    // tiempo en un float de µs: tras ~4,8 h encendida, sumar 1000 µs ya no lo
    // cambiaba y la media salía disparatada (registro 2026-11-29_p5a_ajuste).
    std::uint32_t t_cola_ciclos;
    std::uint16_t mv_min[ENC_N];
    std::uint16_t mv_max[ENC_N];
};
MedidaEnCurso s_med{};

// Lo que se publica (seqlock: impar mientras T_ctrl escribe).
volatile std::uint32_t s_pub_seq = 0;
enc_estado_t s_pub{};
volatile std::uint32_t s_med_seq = 0;
enc_medida_t s_med_pub{};
volatile bool s_ok = false;
volatile bool s_cortar_latido = false;
volatile std::uint32_t s_perdidas_ulp = 0;
volatile std::uint32_t s_sin_ronda_total = 0;

void IRAM_ATTR publicarMedida(float pos_fin[ENC_N], std::uint32_t t_fin_ciclos)
{
    enc_medida_t m{};
    m.seq = s_med.seq;
    const std::uint32_t ciclos = t_fin_ciclos - s_med.t_cola_ciclos;  // vale aunque el contador dé la vuelta
    m.con_cola = s_med.en_cola && ciclos != 0;
    const float dur_us = m.con_cola ? ulp_enc_us(ciclos) : 0.0f;
    for (int i = 0; i < ENC_N; i++) {
        if (m.con_cola) {
            m.rad_s[i] = (pos_fin[i] - s_med.pos_cola[i]) * 1e6f / dur_us;
        }
        m.vueltas[i] = (pos_fin[i] - s_med.pos_ini[i]) / kDosPi;
        m.mv_min[i] = s_med.mv_min[i];
        m.mv_max[i] = s_med.mv_max[i];
    }
    s_med_seq = s_med_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_med_pub = m;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_med_seq = s_med_seq + 1;
}

// Sigue la orden de prueba activa: empieza, mide su cola y la cierra.
void IRAM_ATTR seguirOrden(std::uint32_t ahora_ms, std::uint32_t seq, std::uint32_t restante_ms,
                           const std::uint16_t mv[ENC_N])
{
    float pos[ENC_N];
    for (int i = 0; i < ENC_N; i++) {
        pos[i] = s_est.wheel(static_cast<std::size_t>(i)).position_rad;
    }
    if (s_med.seq != 0 && seq != s_med.seq) {
        publicarMedida(pos, s_ultima.ccount);  // terminó (o la reemplazó otra)
        s_med.seq = 0;
    }
    if (seq != 0 && s_med.seq == 0) {
        s_med.seq = seq;
        s_med.t_cola_ms = ahora_ms + restante_ms / 4;  // sin el primer cuarto, como striker_hw_test
        s_med.en_cola = false;
        for (int i = 0; i < ENC_N; i++) {
            s_med.pos_ini[i] = pos[i];
            s_med.mv_min[i] = 0xFFFF;
            s_med.mv_max[i] = 0;
        }
    }
    if (s_med.seq == 0) {
        return;
    }
    for (int i = 0; i < ENC_N; i++) {
        if (mv[i] < s_med.mv_min[i]) {
            s_med.mv_min[i] = mv[i];
        }
        if (mv[i] > s_med.mv_max[i]) {
            s_med.mv_max[i] = mv[i];
        }
    }
    if (!s_med.en_cola && static_cast<std::int32_t>(ahora_ms - s_med.t_cola_ms) >= 0) {
        s_med.en_cola = true;
        s_med.t_cola_ciclos = s_ultima.ccount;
        for (int i = 0; i < ENC_N; i++) {
            s_med.pos_cola[i] = pos[i];
        }
    }
}

void IRAM_ATTR publicarEstado(const std::uint16_t mv[ENC_N])
{
    s_pub_seq = s_pub_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_pub.hay = true;
    s_pub.ok = s_ok;
    s_pub.ronda = s_ultima.ronda;
    for (int i = 0; i < ENC_N; i++) {
        const auto& w = s_est.wheel(static_cast<std::size_t>(i));
        s_pub.crudo[i] = s_ultima.crudo[i];
        s_pub.mv[i] = mv[i];
        s_pub.angulo_gr[i] = w.angle_rad * (360.0f / kDosPi);
        s_pub.rad_s[i] = w.velocity_rad_s;
        s_pub.vueltas[i] = w.position_rad / kDosPi;
        s_pub.vueltas_ent[i] = w.turns;
        s_pub.vuelta_rad[i] = w.turn_rad;
        s_pub.rechazadas[i] = w.rejected;
        s_pub.resincronizadas[i] = w.resyncs;
    }
    s_pub.sin_ronda = s_sin_ronda_total;
    s_pub.perdidas_ulp = s_perdidas_ulp;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_pub_seq = s_pub_seq + 1;
}

void IRAM_ATTR alAvisoUlp()
{
    supervisor_avisar_vigilante_isr();
}

void IRAM_ATTR alErrorUlp()
{
    supervisor_avisar_ulp_isr();
}

}  // namespace

extern "C" bool encoders_iniciar(void)
{
    s_hay = kRobotElegido.variant != striker::RobotVariant::Unknown;
    if (!s_hay) {
        return true;  // sin robot: ni ULP ni ADC
    }
    ulp_enc_cfg_t cfg{};
    for (int i = 0; i < ENC_N; i++) {
        cfg.canal[i] = kRobotElegido.encoder_adc1_channel[static_cast<std::size_t>(i)];
    }
    cfg.ronda_us = kRondaUs;
    cfg.aviso_ms = kAvisoMs;
    cfg.reinicio_ms = kReinicioMs;
    esp_err_t err = ulp_enc_iniciar(&cfg, &s_previo);
    if (err == ESP_OK) {
        err = ulp_enc_registrar_avisos(alAvisoUlp, alErrorUlp);
    }
    s_inicio_ok = (err == ESP_OK);
    s_error = s_inicio_ok ? "" : esp_err_to_name(err);
    return s_inicio_ok;
}

extern "C" bool encoders_hay(void)
{
    return s_hay;
}

extern "C" bool encoders_inicio_ok(void)
{
    return s_inicio_ok;
}

extern "C" const char* encoders_error(void)
{
    return s_error;
}

extern "C" const ulp_enc_previo_t* encoders_previo(void)
{
    return &s_previo;
}

extern "C" void IRAM_ATTR encoders_latido(void)
{
    if (s_hay && s_inicio_ok && !s_cortar_latido) {
        ulp_enc_latido();
    }
}

extern "C" bool IRAM_ATTR encoders_ciclo(std::uint32_t ahora_ms, std::uint32_t seq_orden, std::uint32_t restante_ms)
{
    if (!s_hay || !s_inicio_ok) {
        return false;
    }
    // Vida del ULP: que su contador de rondas avance (una palabra, se lee entera).
    // Una lectura coherente que falla porque choco con la escritura del ULP no
    // es una perdida: solo se salta esa muestra.
    const std::uint32_t r = ulp_enc_ronda();
    const bool avanza = s_hay_ronda && r != s_ronda_vista;
    s_ronda_vista = r;
    s_hay_ronda = true;
    ulp_enc_muestra_t m;
    const bool nueva = ulp_enc_leer(&m) && (!s_hay_ultima || m.ronda != s_ultima.ronda);
    bool se_perdio = false;
    std::uint16_t mv[ENC_N];
    if (nueva) {
        for (int i = 0; i < ENC_N; i++) {
            mv[i] = ulp_enc_mv(i, m.crudo[i]);
        }
        if (s_hay_ultima) {
            const float dt_us = ulp_enc_us(m.ccount - s_ultima.ccount);
            striker::PerWheel<std::uint16_t> v{{mv[0], mv[1], mv[2]}};
            s_est.update(v, m.invalidos, dt_us * 1e-6f);
        }
        s_ultima = m;
        s_hay_ultima = true;
    } else {
        for (int i = 0; i < ENC_N; i++) {
            mv[i] = s_hay_ultima ? ulp_enc_mv(i, s_ultima.crudo[i]) : 0;
        }
    }
    if (avanza) {
        s_sin_ronda_ms = 0;
        s_ok = true;
    } else {
        s_sin_ronda_total = s_sin_ronda_total + 1;
        if (++s_sin_ronda_ms >= kSinRondaMs && s_ok) {
            s_ok = false;  // el ULP dejó de publicar: UlpLost
            s_perdidas_ulp = s_perdidas_ulp + 1;
            se_perdio = true;
        }
    }

    seguirOrden(ahora_ms, seq_orden, restante_ms, mv);
    publicarEstado(mv);

    if (++s_cuenta_estado >= kPeriodoEstadoMs) {
        s_cuenta_estado = 0;
        estado_ruedas_t e{};
        for (int i = 0; i < ENC_N; i++) {
            e.w_rad_s[i] = s_est.wheel(static_cast<std::size_t>(i)).velocity_rad_s;
        }
        e.estado = s_ok ? 1u : 0u;
        e.t_us = static_cast<std::int64_t>(ahora_ms) * 1000;  // reloj de T_ctrl
        xQueueOverwrite(mb_wheel_state, &e);
    }
    return se_perdio;
}

extern "C" void IRAM_ATTR encoders_velocidades(float v[ENC_N])
{
    for (int i = 0; i < ENC_N; i++) {
        v[i] = (s_hay && s_inicio_ok) ? s_est.wheel(static_cast<std::size_t>(i)).velocity_rad_s : 0.0f;
    }
}

extern "C" void IRAM_ATTR encoders_posiciones(float p[ENC_N])
{
    for (int i = 0; i < ENC_N; i++) {
        p[i] = (s_hay && s_inicio_ok) ? s_est.wheel(static_cast<std::size_t>(i)).position_rad : 0.0f;
    }
}

extern "C" bool encoders_ok(void)
{
    return s_hay && s_inicio_ok && s_ok;
}

extern "C" void encoders_vigilancia(bool activa)
{
    if (s_hay && s_inicio_ok) {
        ulp_enc_vigilancia(activa);
    }
}

extern "C" void encoders_confirmar(void)
{
    if (s_hay && s_inicio_ok) {
        ulp_enc_confirmar();
    }
}

extern "C" bool encoders_calibrar(void)
{
    return s_hay && s_inicio_ok && ulp_enc_calibrar();
}

extern "C" void encoders_cortar_latido(bool cortar)
{
    s_cortar_latido = cortar;
}

extern "C" bool encoders_latido_cortado(void)
{
    return s_cortar_latido;
}

extern "C" bool encoders_medida(std::uint32_t seq, enc_medida_t* m)
{
    std::uint32_t a;
    std::uint32_t b;
    do {
        a = s_med_seq;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        std::memcpy(m, &s_med_pub, sizeof(*m));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        b = s_med_seq;
    } while (a != b || (a & 1u));
    return m->seq == seq && seq != 0;
}

extern "C" void encoders_estado(enc_estado_t* e)
{
    if (!s_hay || !s_inicio_ok) {
        std::memset(e, 0, sizeof(*e));
        return;
    }
    std::uint32_t a;
    std::uint32_t b;
    do {
        a = s_pub_seq;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        std::memcpy(e, &s_pub, sizeof(*e));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        b = s_pub_seq;
    } while (a != b || (a & 1u));
}

extern "C" void encoders_rango(int i, std::uint16_t* mv_min, std::uint16_t* mv_max)
{
    const striker::EncoderRange& r = kRobotElegido.encoder_range[static_cast<std::size_t>(i)];
    *mv_min = r.mv_min;
    *mv_max = r.mv_max;
}

extern "C" int encoders_canal(int i)
{
    return kRobotElegido.encoder_adc1_channel[static_cast<std::size_t>(i)];
}

extern "C" std::uint32_t encoders_tam_programa(void)
{
    return static_cast<std::uint32_t>(ulp_main_bin_end - ulp_main_bin_start);
}
