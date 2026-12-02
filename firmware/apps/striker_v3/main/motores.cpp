// Striker v3 - motores para el código en C (P4a y P5a). Ver motores.h.
//
// Raíz de composición de los motores: crea el objeto EscMotors del robot
// elegido (robot.cpp) y los PID de rueda (striker::PidExt), y los usa a través
// de su tipo concreto (clases final), así que las llamadas del lazo de T_ctrl
// son directas y quedan en IRAM.
//
// PID de rueda (P5a, D35). La medida es la del banco de autotuning: la
// velocidad de EncoderVelocity (filtro de 0,99) pasa por un segundo filtro de
// primer orden de 10 Hz (bench_pid_autotuning, control_main.c, vTaskControl), y
// el PID es la forma discreta de pid_ext con Ts = 1 ms. Diferencias con el
// banco, todas de seguridad: la salida queda entre 0 y +límite (o entre
// -límite y 0) en vez de ±80 %, así que una rueda nunca cambia de sentido
// durante un escalón; la orden dura lo pedido (≤ 5 s); y si la rueda no sigue
// la consigna con la salida en el límite durante 500 ms, se detiene.
//
// Autotuning (P5b, D38): la orden ORDEN_AUTOTUNE recorre la trayectoria de
// excitación del banco (striker_domain/excitation_trajectory.hpp) con los PID
// de las tres ruedas y pone una muestra de 64 B por ms en sb_autotune, sin
// esperar, para T_autotune. La salida va de -límite a +límite (la consigna
// cambia de sentido), con el límite de Autotune de menuconfig; termina con la
// trayectoria (15,7 s) o si una rueda no sigue la consigna con la salida en el
// límite durante 1 s (una inversión de sentido del ESC ya tarda ~0,3 s).
#include "motores.h"

#include <cmath>
#include <cstring>

#include "encoders.h"
#include "esc_motors.hpp"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"
#include "striker_domain/excitation_trajectory.hpp"
#include "striker_domain/pid_ext.hpp"
#include "striker_domain/stall_detector.hpp"

#include "primitivas.h"
#include "robot.hpp"

using striker::Status;

namespace {

striker::EscMotors s_motores{kRobotElegido};
bool s_inicio_ok = true;
Status s_error = Status::Ok;

// --- PID de rueda (P5a). Solo T_ctrl toca esto, salvo donde se dice. ---
// exp(-2π · 10 Hz · 1 ms): el segundo filtro del banco (control_main.c, con
// PI = 3,14159 como allí).
constexpr float kBetaPid = 0.93910146f;
constexpr float kPeriodoS = 0.001f;  // Ts = 1 ms, como SAMPLE_TIME del banco
constexpr float kLimiteMax = static_cast<float>(CONFIG_STRIKER_MOTOR_MAX_PCT);
// Atasco (StallDetector): salida al 95 % del límite o más y rueda por debajo del
// 20 % de la consigna durante 500 ms (escalón) o 1 s (autotuning); la cuenta vuelve
// a cero tras 50 ms seguidos sin atasco.
constexpr std::uint32_t kAtascoMs = 500;
constexpr float kAtascoFraccion = 0.2f;
constexpr float kAtascoFraccionSalida = 0.95f;
constexpr std::uint32_t kAtascoGraciaMs = 50;
constexpr std::uint32_t kRegMax = CONFIG_STRIKER_MOTOR_MAX_MS;  // una muestra por ms
constexpr float kKpMax = 20.0f;
constexpr float kKiMax = 0.5f;
constexpr float kKdMax = 0.5f;
constexpr float kLimiteAutotune = static_cast<float>(CONFIG_STRIKER_AUTOTUNE_MAX_PCT);
constexpr std::uint32_t kAtascoAutotuneMs = 1000;
constexpr float kAtascoConsignaMin = 2.0f;  // rad/s: con consignas menores no se revisa
constexpr striker::StallDetector::Config kAtascoEscalon{kAtascoMs, kAtascoGraciaMs, kAtascoFraccionSalida,
                                                        kAtascoFraccion, 0.1f};
constexpr striker::StallDetector::Config kAtascoAutotune{kAtascoAutotuneMs, kAtascoGraciaMs, kAtascoFraccionSalida,
                                                         kAtascoFraccion, kAtascoConsignaMin};
// Navegación (P6b): consignas de T_nav con más de 30 ms → cero (E1, fallas);
// 200 ms seguidos sin consignas → fin de la orden. Atasco como en el autotuning.
constexpr std::int64_t kNavVencidaUs = 30000;
constexpr std::uint32_t kNavSinConsignaMs = 200;

striker::PidExt s_pid[3];
float s_medida[3];                // velocidad que ve el PID (rad/s)
striker::WheelGains s_ganancias;  // las que usa T_ctrl (se toman de mb_gains)
striker::StallDetector s_atasco_escalon;

// Autotuning: lo escribe solo T_ctrl.
striker::ExcitationTrajectory s_tray;
float s_e1[3];  // e(k-1) y e(k-2) de cada rueda, en cero al empezar cada pasada
float s_e2[3];
striker::StallDetector s_at_atasco[3];
std::uint32_t s_nav_sin_consigna;  // ms seguidos con la consigna vencida (solo T_ctrl)
// Lo que ve y aplica el PID de cada rueda en Teleop y Ruta, para el registro de
// T_nav, y el ultimo atasco (P6b). Floats de 32 bits: su lectura no se parte.
volatile float s_nav_medida[3];
volatile float s_nav_salida[3];
volatile std::int32_t s_atasco_rueda = -1;
volatile float s_atasco_r;
volatile float s_atasco_y;
volatile float s_atasco_u;
std::uint32_t s_nav_vencidas;      // ms con la consigna vencida en la orden
// Ultima consigna vencida (P7, 7.5): la escribe T_ctrl con un seqlock
// (s_venc_seq impar mientras la cambia); la consola la copia.
volatile std::int64_t s_venc_ultima_us;
volatile std::int64_t s_venc_us;
volatile std::int64_t s_venc_fin_us;
volatile std::uint32_t s_venc_seq;
volatile std::uint32_t s_at_muestras = 0;
volatile std::uint32_t s_at_perdidas = 0;

// Registro del último escalón: lo escribe T_ctrl; la cabecera se copia con un
// seqlock (s_reg_seq impar mientras T_ctrl la cambia). En RAM interna (30 KB
// con 5 s), como todo lo que toca el lazo. s_reg_giro es el giro de la rueda
// desde el inicio, sin filtrar: un salto de la medida se ve ahí en una sola
// muestra, y un giro de verdad, como una curva (P5b, punto 4 de la guía 9).
std::int16_t s_reg_med[kRegMax];
std::int16_t s_reg_sal[kRegMax];
std::int16_t s_reg_giro[kRegMax];
float s_reg_pos0 = 0.0f;
float s_pos[3];  // giro acumulado de cada rueda (rad), leído en cada ciclo
motores_registro_t s_reg{};
volatile std::uint32_t s_reg_seq = 0;
bool s_reg_abierto = false;

// Estado de las órdenes de prueba: lo escribe solo T_ctrl. La consola lo copia
// con un seqlock (s_prueba_seq impar mientras T_ctrl lo cambia).
prueba_motor_t s_prueba;
volatile std::uint32_t s_prueba_seq;
volatile std::uint32_t s_activa;  // seq de la orden activa (0 = ninguna)
volatile std::uint32_t s_fin;     // (seq << 8) | motivo de la última que terminó

void IRAM_ATTR publicar()
{
    s_activa = s_prueba.seq_activa;
    s_fin = ((s_prueba.fin_seq & 0xFFFFFFu) << 8) | s_prueba.fin_motivo;
}

void IRAM_ATTR regAbrir()
{
    s_reg_seq = s_reg_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
}

void IRAM_ATTR regCerrar()
{
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_reg_seq = s_reg_seq + 1;
}

// Centésimas en 16 bits, con saturación (±327 rad/s o %).
std::int16_t IRAM_ATTR centesimas(float x)
{
    float c = x * 100.0f;
    if (!(c == c)) {
        c = 0.0f;  // NaN
    }
    c = (c > 32767.0f) ? 32767.0f : c;
    c = (c < -32767.0f) ? -32767.0f : c;
    return static_cast<std::int16_t>(c + ((c >= 0.0f) ? 0.5f : -0.5f));
}

void IRAM_ATTR registroIniciar(const striker::PidGains& g, float lim)
{
    regAbrir();
    s_reg.seq = s_prueba.seq_activa;
    s_reg.version = s_reg.version + 1;
    s_reg.completo = false;
    s_reg.motivo = PM_FIN_NINGUNO;
    s_reg.rueda = s_prueba.rueda;
    s_reg.consigna_rad_s = s_prueba.consigna_rad_s;
    s_reg.limite_pct = lim;
    s_reg.kp = g.kp;
    s_reg.ki = g.ki;
    s_reg.kd = g.kd;
    s_reg.n = 0;
    regCerrar();
    s_reg_pos0 = s_pos[s_prueba.rueda];
    s_reg_abierto = true;
}

void IRAM_ATTR registroAnotar(float y, float u)
{
    const std::uint32_t n = s_reg.n;
    if (n >= kRegMax) {
        return;
    }
    s_reg_med[n] = centesimas(y);
    s_reg_sal[n] = centesimas(u);
    s_reg_giro[n] = centesimas(s_pos[s_reg.rueda] - s_reg_pos0);
    regAbrir();
    s_reg.n = n + 1;
    regCerrar();
}

// Si la orden registrada ya no es la activa, el registro queda completo.
void IRAM_ATTR registroCerrarSiTermino()
{
    if (!s_reg_abierto || s_prueba.seq_activa == s_reg.seq) {
        return;
    }
    regAbrir();
    s_reg.completo = true;
    s_reg.motivo = (s_prueba.fin_seq == s_reg.seq) ? s_prueba.fin_motivo : static_cast<std::uint8_t>(PM_FIN_REEMPLAZADA);
    regCerrar();
    s_reg_abierto = false;
}

// Un paso del PID de la orden de velocidad activa. Devuelve la potencia de su
// rueda (0 si la orden se detuvo aquí).
float IRAM_ATTR pasoVelocidad()
{
    const std::size_t i = s_prueba.rueda;  // 0..2: prueba_motor descarta las demás
    const float r = s_prueba.consigna_rad_s;
    float lim = s_prueba.limite_pct;
    lim = (lim < kLimiteMax) ? lim : kLimiteMax;
    striker::PidExt& pid = s_pid[i];
    if (s_prueba.recien) {
        // Ganancias vigentes: se aplican solo aquí, con el PID detenido.
        striker::WheelGains g;
        if (xQueuePeek(mb_gains, &g, 0) == pdTRUE) {
            s_ganancias = g;
        }
        const striker::PidGains& k = s_ganancias.wheel[i];
        const bool ok = pid.setGains(k) == Status::Ok &&
                        pid.configure(kPeriodoS, (r > 0.0f) ? 0.0f : -lim, (r > 0.0f) ? lim : 0.0f) == Status::Ok;
        if (!ok) {
            prueba_motor_terminar(&s_prueba, PM_FIN_CORTADA);
            return 0.0f;
        }
        pid.reset();
        s_atasco_escalon.configure(kAtascoEscalon);
        registroIniciar(k, lim);
    }
    const float y = s_medida[i];
    const float u = pid.update(r, y);
    if (s_atasco_escalon.update(u, lim, r, y)) {
        registroAnotar(y, 0.0f);
        prueba_motor_terminar(&s_prueba, PM_FIN_ATASCO);
        return 0.0f;
    }
    registroAnotar(y, u);
    return u;
}

// Un paso de la trayectoria de excitación: consignas, PID de las tres ruedas y
// muestra para T_autotune. Escribe la potencia de cada rueda (en cero si la
// orden terminó aquí).
void IRAM_ATTR pasoAutotune(std::uint32_t ahora_ms, float pct[3])
{
    float lim = s_prueba.limite_pct;
    lim = (lim < kLimiteAutotune) ? lim : kLimiteAutotune;
    if (s_prueba.recien) {
        striker::WheelGains g;
        if (xQueuePeek(mb_gains, &g, 0) == pdTRUE) {
            s_ganancias = g;
        }
        for (std::size_t i = 0; i < 3; i++) {
            const bool ok = s_pid[i].setGains(s_ganancias.wheel[i]) == Status::Ok &&
                            s_pid[i].configure(kPeriodoS, -lim, lim) == Status::Ok;
            if (!ok) {
                prueba_motor_terminar(&s_prueba, PM_FIN_CORTADA);
                pct[0] = pct[1] = pct[2] = 0.0f;
                return;
            }
            s_pid[i].reset();
            s_e1[i] = 0.0f;
            s_e2[i] = 0.0f;
            s_at_atasco[i].configure(kAtascoAutotune);
        }
        s_tray.reset(s_prueba.consigna_rad_s);  // la escala
        s_at_muestras = 0;
        s_at_perdidas = 0;
    }
    striker::PerWheel<float> sp{};
    if (!s_tray.step(sp)) {
        prueba_motor_terminar(&s_prueba, PM_FIN_TIEMPO);
        pct[0] = pct[1] = pct[2] = 0.0f;
        return;
    }
    striker::AutotuneSample m;
    m.timestamp_ms = ahora_ms;
    for (std::size_t i = 0; i < 3; i++) {
        const float y = s_medida[i];
        const float r = sp[i];
        const float u = s_pid[i].update(r, y);
        if (s_at_atasco[i].update(u, lim, r, y)) {
            s_atasco_rueda = static_cast<std::int32_t>(i);
            s_atasco_r = r;
            s_atasco_y = y;
            s_atasco_u = u;
            prueba_motor_terminar(&s_prueba, PM_FIN_ATASCO);
            pct[0] = pct[1] = pct[2] = 0.0f;
            return;
        }
        pct[i] = u;
        const float e = r - y;
        m.motor_state[i] = y;
        m.motor_setpoint[i] = r;
        m.errors[i][0] = e;
        m.errors[i][1] = s_e1[i];
        m.errors[i][2] = s_e2[i];
        s_e2[i] = s_e1[i];
        s_e1[i] = e;
    }
    // Sin esperar y nunca a medias: una muestra cortada desalinearía el flujo.
    if (xStreamBufferSpacesAvailable(sb_autotune) >= sizeof(m)) {
        xStreamBufferSend(sb_autotune, &m, sizeof(m), 0);
        s_at_muestras = s_at_muestras + 1;
    } else {
        s_at_perdidas = s_at_perdidas + 1;
    }
}

// Teleop y Ruta (P6b): el PID de cada rueda hacia la consigna de T_nav.
void IRAM_ATTR pasoNav(float pct[3])
{
    float lim = s_prueba.limite_pct;
    lim = (lim < kLimiteAutotune) ? lim : kLimiteAutotune;
    if (s_prueba.recien) {
        striker::WheelGains g;
        if (xQueuePeek(mb_gains, &g, 0) == pdTRUE) {
            s_ganancias = g;
        }
        for (std::size_t i = 0; i < 3; i++) {
            const bool ok = s_pid[i].setGains(s_ganancias.wheel[i]) == Status::Ok &&
                            s_pid[i].configure(kPeriodoS, -lim, lim) == Status::Ok;
            if (!ok) {
                prueba_motor_terminar(&s_prueba, PM_FIN_CORTADA);
                pct[0] = pct[1] = pct[2] = 0.0f;
                return;
            }
            s_pid[i].reset();
            s_at_atasco[i].configure(kAtascoAutotune);
        }
        s_nav_sin_consigna = 0;
        s_nav_vencidas = 0;
    }
    consigna_ruedas_t sp;
    const std::int64_t ahora = esp_timer_get_time();
    const bool hay = xQueuePeek(mb_wheel_sp, &sp, 0) == pdTRUE;
    const bool fresca = hay && (ahora - sp.t_us) <= kNavVencidaUs;
    if (fresca) {
        s_nav_sin_consigna = 0;
    } else {
        s_nav_vencidas = s_nav_vencidas + 1;
        if (s_nav_sin_consigna == 0) {  // se acaba de vencer: desde aqui, ruedas a cero
            s_venc_seq = s_venc_seq + 1;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            s_venc_ultima_us = hay ? sp.t_us : 0;
            s_venc_us = ahora;
            s_venc_fin_us = 0;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            s_venc_seq = s_venc_seq + 1;
        }
        if (++s_nav_sin_consigna >= kNavSinConsignaMs) {
            s_venc_seq = s_venc_seq + 1;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            s_venc_fin_us = ahora;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            s_venc_seq = s_venc_seq + 1;
            prueba_motor_terminar(&s_prueba, PM_FIN_SIN_CONSIGNA);
            pct[0] = pct[1] = pct[2] = 0.0f;
            return;
        }
    }
    for (std::size_t i = 0; i < 3; i++) {
        const float y = s_medida[i];
        const float r = fresca ? sp.w_rad_s[i] : 0.0f;
        const float u = s_pid[i].update(r, y);
        s_nav_medida[i] = y;
        s_nav_salida[i] = u;
        if (s_at_atasco[i].update(u, lim, r, y)) {
            s_atasco_rueda = static_cast<std::int32_t>(i);
            s_atasco_r = r;
            s_atasco_y = y;
            s_atasco_u = u;
            prueba_motor_terminar(&s_prueba, PM_FIN_ATASCO);
            pct[0] = pct[1] = pct[2] = 0.0f;
            return;
        }
        pct[i] = u;
    }
}

}  // namespace

extern "C" void motores_nav_ruedas(float medida[3], float salida[3])
{
    for (int i = 0; i < 3; i++) {
        medida[i] = s_nav_medida[i];
        salida[i] = s_nav_salida[i];
    }
}

extern "C" void motores_consigna_vencida(motores_vencida_t* v)
{
    std::uint32_t antes;
    do {  // impar o cambiado: T_ctrl la estaba escribiendo, otra vez
        antes = s_venc_seq;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        v->ultima_us = s_venc_ultima_us;
        v->vencida_us = s_venc_us;
        v->fin_us = s_venc_fin_us;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
    } while ((antes & 1u) != 0 || antes != s_venc_seq);
    v->seq = antes;
}

extern "C" int motores_ultimo_atasco(float* consigna, float* medida, float* salida)
{
    *consigna = s_atasco_r;
    *medida = s_atasco_y;
    *salida = s_atasco_u;
    return static_cast<int>(s_atasco_rueda);
}

namespace {

const char* textoStatus(Status st)
{
    switch (st) {
    case Status::Ok:
        return "";
    case Status::InvalidArgument:
        return "configuracion de pines o pulsos no valida";
    case Status::Fault:
        return "no hay recursos libres del MCPWM";
    case Status::Unsupported:
        return "sin robot";
    default:
        return "error del driver MCPWM";
    }
}

}  // namespace

extern "C" bool motores_hay_robot(void)
{
    return kRobotElegido.variant != striker::RobotVariant::Unknown;
}

extern "C" const char* motores_robot_nombre(void)
{
    return robot_nombre();
}

extern "C" const char* motores_nombre(int i)
{
    return robot_nombre_motor(i);
}

extern "C" bool motores_iniciar(void)
{
    s_ganancias = kGananciasIniciales;  // hasta que T_supervisor publique en mb_gains
    if (!motores_hay_robot()) {
        s_inicio_ok = true;  // nada que configurar: ningún pin se toca
        return true;
    }
    s_error = s_motores.init();
    s_inicio_ok = (s_error == Status::Ok);
    return s_inicio_ok;
}

extern "C" bool motores_listos(void)
{
    return s_motores.ready();
}

extern "C" bool motores_inicio_ok(void)
{
    return s_inicio_ok;
}

extern "C" const char* motores_error(void)
{
    return textoStatus(s_error);
}

extern "C" void motores_armar(void)
{
    s_motores.arm();
}

extern "C" void motores_desarmar(void)
{
    s_motores.disarm();
}

extern "C" bool motores_armados(void)
{
    return s_motores.armed();
}

extern "C" void IRAM_ATTR motores_ciclo(std::uint32_t ahora_ms)
{
    // Medida del PID: segundo filtro del banco, siempre, para que al empezar
    // un escalón ya esté al día.
    float v[3];
    encoders_velocidades(v);
    encoders_posiciones(s_pos);
    for (int i = 0; i < 3; i++) {
        s_medida[i] = kBetaPid * s_medida[i] + (1.0f - kBetaPid) * v[i];
    }
    if (!s_motores.ready()) {
        return;
    }
    orden_motor_t orden;
    const bool hay = xQueuePeek(mb_motor_test, &orden, 0) == pdTRUE;
    float pct[3];
    s_prueba_seq = s_prueba_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    const bool activa = prueba_motor_paso(&s_prueba, hay ? &orden : nullptr, s_motores.armed(), ahora_ms, pct);
    registroCerrarSiTermino();  // la anterior terminó o la reemplazó esta
    if (activa && s_prueba.tipo == ORDEN_POTENCIA) {
        // EscMotors satura al techo de Autotune, que puede pasar de 30 %: las
        // órdenes de potencia fija se recortan aquí a su propio límite.
        for (int i = 0; i < 3; i++) {
            pct[i] = (pct[i] > kLimiteMax) ? kLimiteMax : pct[i];
            pct[i] = (pct[i] < -kLimiteMax) ? -kLimiteMax : pct[i];
        }
    } else if (activa && s_prueba.tipo == ORDEN_VELOCIDAD) {
        pct[s_prueba.rueda] = pasoVelocidad();
        registroCerrarSiTermino();  // se detuvo en este paso
    } else if (activa && s_prueba.tipo == ORDEN_AUTOTUNE) {
        pasoAutotune(ahora_ms, pct);
    } else if (activa && s_prueba.tipo == ORDEN_NAV) {
        pasoNav(pct);
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_prueba_seq = s_prueba_seq + 1;
    publicar();  // después del registro: quien ve el fin ya lo encuentra completo

    striker::MotorCommand cmd;
    cmd.duty_pct[0] = pct[0];
    cmd.duty_pct[1] = pct[1];
    cmd.duty_pct[2] = pct[2];
    s_motores.set(cmd);  // desarmado: escribe la parada
}

extern "C" void IRAM_ATTR motores_parar(void)
{
    s_motores.stopAll();
    s_prueba_seq = s_prueba_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    prueba_motor_cortar(&s_prueba);
    registroCerrarSiTermino();
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_prueba_seq = s_prueba_seq + 1;
    publicar();
}

extern "C" std::uint32_t IRAM_ATTR motores_orden_ctrl(std::uint32_t* restante_ms)
{
    *restante_ms = s_prueba.restante_ms;
    return s_prueba.seq_activa;
}

extern "C" int motores_limite_pct(void)
{
    return CONFIG_STRIKER_MOTOR_MAX_PCT;
}

extern "C" int motores_limite_ms(void)
{
    return CONFIG_STRIKER_MOTOR_MAX_MS;
}

extern "C" void motores_anchos(float pct, std::uint16_t* acelerador_us, std::uint16_t* sentido_us)
{
    const bldc_modelo_t& m = s_motores.model();
    const bool atras = pct < 0.0f;
    *acelerador_us = bldc_ancho_acelerador_us(&m, atras ? -pct : pct);
    *sentido_us = bldc_ancho_sentido_us(&m, atras);
}

extern "C" std::uint32_t motores_orden_activa(void)
{
    return s_activa;
}

extern "C" std::uint32_t motores_fin(void)
{
    return s_fin;
}

extern "C" void motores_estado(motores_estado_t* e)
{
    std::memset(e, 0, sizeof(*e));
    e->hay_robot = motores_hay_robot();
    e->listos = s_motores.ready();
    e->armados = s_motores.armed();
    e->robot = robot_nombre();
    e->limite_pct = CONFIG_STRIKER_MOTOR_MAX_PCT;
    e->limite_ms = CONFIG_STRIKER_MOTOR_MAX_MS;
    e->parada_us = s_motores.model().parada_us;
    e->paso_us = s_motores.model().paso_us;
    for (int i = 0; i < 3; i++) {
        const striker::EscPins& p = kRobotElegido.esc[static_cast<std::size_t>(i)];
        const striker::hal::EscPwmChannel& ch = s_motores.channel(static_cast<std::size_t>(i));
        e->motor[i].nombre = robot_nombre_motor(i);
        e->motor[i].pin_acelerador = p.throttle_gpio;
        e->motor[i].pin_sentido = p.direction_gpio;
        e->motor[i].grupo = p.mcpwm_group;
        e->motor[i].acelerador_us = ch.throttleUs();
        e->motor[i].sentido_us = ch.directionUs();
        if (ch.ready()) {
            e->periodo_us = static_cast<std::uint16_t>(ch.periodUs());
        }
    }

    // Copia coherente del estado de las órdenes (seqlock con T_ctrl).
    prueba_motor_t copia;
    std::uint32_t s1;
    std::uint32_t s2;
    do {
        s1 = s_prueba_seq;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        std::memcpy(&copia, &s_prueba, sizeof(copia));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        s2 = s_prueba_seq;
    } while (s1 != s2 || (s1 & 1u));
    e->seq_activa = copia.seq_activa;
    e->tipo_activa = copia.tipo;
    e->rueda_activa = copia.rueda;
    e->consigna_activa = copia.seq_activa ? copia.consigna_rad_s : 0.0f;
    for (int i = 0; i < 3; i++) {
        e->pct_activa[i] = copia.seq_activa ? copia.pct[i] : 0.0f;
    }
    e->restante_ms = copia.restante_ms;
    e->aplicadas = copia.aplicadas;
    std::memcpy(e->terminadas, copia.terminadas, sizeof(e->terminadas));
}

extern "C" const char* motores_texto_fin(std::uint8_t motivo)
{
    switch (motivo) {
    case PM_FIN_TIEMPO:
        return "tiempo cumplido";
    case PM_FIN_DESARMADO:
        return "detenido al salir del modo armado";
    case PM_FIN_REEMPLAZADA:
        return "reemplazada por otra orden";
    case PM_FIN_DESCARTADA:
        return "descartada: llego con los motores desarmados";
    case PM_FIN_CORTADA:
        return "detenido por T_ctrl (activaciones perdidas o ULP perdido)";
    case PM_FIN_ATASCO:
        return "detenido: la rueda no seguia la consigna con la salida al limite (frenada o encoder)";
    case PM_FIN_SIN_CONSIGNA:
        return "detenido: T_nav dejo de enviar consignas de rueda (200 ms)";
    default:
        return "";
    }
}

extern "C" int motores_limite_autotune_pct(void)
{
    return CONFIG_STRIKER_AUTOTUNE_MAX_PCT;
}

extern "C" std::uint32_t motores_duracion_autotune_ms(void)
{
    return striker::ExcitationTrajectory::durationMs();
}

extern "C" void motores_autotune(motores_autotune_t* a)
{
    a->ms = s_tray.elapsedMs();
    a->tramo = s_tray.segment();
    a->muestras = s_at_muestras;
    a->perdidas = s_at_perdidas;
}

extern "C" void motores_ganancias_banco(int i, float* kp, float* ki, float* kd)
{
    const striker::PidGains& g = kGananciasBanco.wheel[static_cast<std::size_t>(i)];
    *kp = g.kp;
    *ki = g.ki;
    *kd = g.kd;
}

extern "C" void motores_ganancias_iniciales(int i, float* kp, float* ki, float* kd)
{
    const striker::PidGains& g = kGananciasIniciales.wheel[static_cast<std::size_t>(i)];
    *kp = g.kp;
    *ki = g.ki;
    *kd = g.kd;
}

extern "C" bool motores_ganancias_validas(float kp, float ki, float kd)
{
    return std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd) && kp >= 0.0f && kp <= kKpMax &&
           ki >= 0.0f && ki <= kKiMax && kd >= 0.0f && kd <= kKdMax;
}

extern "C" void motores_publicar_ganancias(const float kp[3], const float ki[3], const float kd[3],
                                           std::uint32_t version, std::uint8_t fuente)
{
    striker::WheelGains g{};
    for (std::size_t i = 0; i < 3; i++) {
        g.wheel[i].kp = kp[i];
        g.wheel[i].ki = ki[i];
        g.wheel[i].kd = kd[i];
    }
    g.version = version;
    g.source = fuente;
    xQueueOverwrite(mb_gains, &g);
}

extern "C" bool motores_registro(motores_registro_t* r)
{
    std::uint32_t a;
    std::uint32_t b;
    do {
        a = s_reg_seq;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        std::memcpy(r, &s_reg, sizeof(*r));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        b = s_reg_seq;
    } while (a != b || (a & 1u));
    return r->seq != 0;
}

extern "C" bool motores_metricas(std::uint32_t seq, motores_registro_t* r, escalon_metricas_t* m)
{
    if (!motores_registro(r) || r->seq != seq || !r->completo) {
        return false;
    }
    const bool ok =
        escalon_metricas(s_reg_med, s_reg_sal, r->n, MOTORES_REG_ESCALA, r->consigna_rad_s, r->limite_pct, m);
    motores_registro_t despues;
    motores_registro(&despues);
    return ok && despues.version == r->version;  // nadie empezó otro mientras tanto
}

extern "C" bool motores_muestra(std::uint32_t version, std::uint32_t i, float* medida_rad_s, float* salida_pct,
                                float* giro_rad)
{
    motores_registro_t a;
    motores_registro(&a);
    if (a.version != version || i >= a.n) {
        return false;
    }
    const std::int16_t y = s_reg_med[i];
    const std::int16_t u = s_reg_sal[i];
    const std::int16_t g = s_reg_giro[i];
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    motores_registro_t b;
    motores_registro(&b);
    if (b.version != version) {
        return false;
    }
    *medida_rad_s = static_cast<float>(y) * MOTORES_REG_ESCALA;
    *salida_pct = static_cast<float>(u) * MOTORES_REG_ESCALA;
    *giro_rad = static_cast<float>(g) * MOTORES_REG_ESCALA;
    return true;
}
