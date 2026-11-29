// Striker v3 - IMU TM151 para el código en C (P4c). Ver imu.h.
//
// Raíz de composición de la IMU: arma Tm151Imu con los pines del robot
// elegido (robot.cpp), la abre desde app_main y la usa desde T_imu.
#include "imu.h"

#include <cmath>
#include <cstring>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "tm151_imu.hpp"

#include "primitivas.h"
#include "robot.hpp"

namespace {

constexpr int kPuerto = 1;                  // UART1 (la UART0 es la consola)
constexpr std::uint32_t kBaudios = 115200;  // la TM151 de Striker 1 (striker_hw_test)
constexpr std::uint32_t kSinDatosMs = 100;  // para anotar el error "sin datos"
constexpr float kGradosPorRad = 57.2957795f;

bool hayImu()
{
    return kRobotElegido.variant != striker::RobotVariant::Unknown &&
           kRobotElegido.imu == striker::ImuType::Tm151Uart && kRobotElegido.imu_uart.tx >= 0 &&
           kRobotElegido.imu_uart.rx >= 0;
}

striker::Tm151Config configDelRobot()
{
    striker::Tm151Config c;
    c.uart_port = kPuerto;
    c.tx_gpio = kRobotElegido.imu_uart.tx;
    c.rx_gpio = kRobotElegido.imu_uart.rx;
    c.baud = kBaudios;
    return c;
}

striker::Tm151Imu s_imu{configDelRobot()};
bool s_hay = false;
bool s_inicio_ok = true;
const char* s_error = "";
volatile bool s_muda = false;

// Para T_supervisor: un entero de 32 bits se lee entero desde el otro núcleo.
volatile std::uint32_t s_ultimo_ok_ms = 0;
volatile bool s_hay_ok = false;

// Lo que se publica para la consola (seqlock: impar mientras T_imu escribe).
struct Publicado {
    bool hay_muestra;
    std::uint32_t primera_ms;
    float rumbo_gr;
    float giro_gr_s;
    float sesgo_gr_s;
    bool sesgo_ok;
    bool quieto;
    float alabeo_gr;
    float cabeceo_gr;
    float acel_g[3];
    float mag_modulo;
    std::uint32_t marca_us;
    std::uint16_t de_id;
    bool hay_estado;
    float temperatura_c;
    std::uint16_t frecuencia_hz;
    striker::Tm151Counters cnt;
    const char* ultimo_error;
    std::uint32_t ultimo_error_ms;
};
Publicado s_t{};  // solo T_imu
volatile std::uint32_t s_pub_seq = 0;
Publicado s_pub{};

std::uint32_t ahoraMs()
{
    return static_cast<std::uint32_t>(esp_timer_get_time() / 1000);
}

void publicar()
{
    s_pub_seq = s_pub_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_pub = s_t;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_pub_seq = s_pub_seq + 1;
}

void anotarError(const char* texto)
{
    s_t.ultimo_error = texto;
    s_t.ultimo_error_ms = ahoraMs();
}

}  // namespace

extern "C" bool imu_iniciar(void)
{
    s_t.ultimo_error = "";
    s_hay = hayImu();
    if (!s_hay) {
        return true;
    }
    striker::Status st = s_imu.init();
    if (st != striker::Status::Ok) {
        s_inicio_ok = false;
        s_error = (st == striker::Status::InvalidArgument) ? "puerto o pines no validos" : "el driver de la UART fallo";
        return false;
    }
    return true;
}

extern "C" bool imu_hay(void)
{
    return s_hay;
}

extern "C" bool imu_inicio_ok(void)
{
    return s_inicio_ok;
}

extern "C" const char* imu_error(void)
{
    return s_error;
}

extern "C" std::uint32_t imu_periodo_ms(void)
{
    return IMU_PERIODO_MS;
}

extern "C" void imu_ciclo(std::int64_t liberacion_us)
{
    if (!s_hay || !s_inicio_ok) {
        return;
    }
    std::int64_t inicio = esp_timer_get_time();
    med_registrar(&g_med_imu_inicio, (inicio > liberacion_us) ? static_cast<std::uint32_t>(inicio - liberacion_us) : 0);

    const striker::Tm151Counters antes = s_imu.counters();
    striker::ImuSample m{};
    striker::Status st = s_imu.read(m);
    const striker::Tm151Read& r = s_imu.last();
    const striker::Tm151Counters& c = s_imu.counters();
    for (int k = 0; k < r.n_dt; k++) {
        med_registrar(&g_med_imu_dt, r.dt_us[k]);
    }

    if (st == striker::Status::Ok) {
        xQueueOverwrite(mb_imu, &m);
        const striker::GyroHeading::State& h = s_imu.heading();
        const tm151_crudo_t& cr = s_imu.raw();
        s_t.rumbo_gr = h.yaw_rad * kGradosPorRad;
        s_t.giro_gr_s = h.rate_rad_s * kGradosPorRad;
        s_t.sesgo_gr_s = h.bias_rad_s * kGradosPorRad;
        s_t.sesgo_ok = h.bias_ok;
        s_t.quieto = h.still;
        s_t.alabeo_gr = s_imu.rollDeg();
        s_t.cabeceo_gr = s_imu.pitchDeg();
        for (int i = 0; i < 3; i++) {
            s_t.acel_g[i] = striker::Tm151Imu::kAccelSign * cr.acel_g[i];  // +1 g en z, quieta
        }
        s_t.mag_modulo = std::sqrt(cr.mag[0] * cr.mag[0] + cr.mag[1] * cr.mag[1] + cr.mag[2] * cr.mag[2]);
        s_t.marca_us = cr.marca_us;
        s_t.de_id = s_imu.imuId();
        std::uint32_t ms = static_cast<std::uint32_t>(m.t_us / 1000);
        if (!s_t.hay_muestra) {
            s_t.hay_muestra = true;
            s_t.primera_ms = ms;
        }
        s_ultimo_ok_ms = ms;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        s_hay_ok = true;
    }
    if (s_imu.haveStatus()) {
        s_t.hay_estado = true;
        s_t.temperatura_c = s_imu.statusFrame().temperatura_c;
        s_t.frecuencia_hz = s_imu.statusFrame().frecuencia_hz;
    }

    // Errores, para la consola y para el aviso del supervisor.
    if (c.restarts != antes.restarts) {
        anotarError("la TM151 se reinicio (su reloj volvio a empezar)");
    } else if (c.gaps != antes.gaps) {
        anotarError("hueco de mas de 250 ms entre dos muestras");
    } else if (c.crc_bad != antes.crc_bad) {
        anotarError("CRC malo");
    } else if (st != striker::Status::Ok && s_hay_ok && ahoraMs() - s_ultimo_ok_ms >= kSinDatosMs) {
        const char* texto = s_muda ? "sin datos (imu muda)" : "sin datos";
        if (std::strcmp(s_t.ultimo_error ? s_t.ultimo_error : "", texto) != 0) {
            anotarError(texto);
        }
    } else if (st != striker::Status::Ok && !s_hay_ok && c.requests != antes.requests) {
        anotarError(s_muda ? "sin datos (imu muda)" : "sin datos: se le piden muestras");
    }

    s_t.cnt = c;
    med_registrar(&g_med_imu_cpu, r.cpu_cycles);
    publicar();
}

extern "C" std::uint32_t imu_edad_ms(void)
{
    if (!s_hay_ok) {
        return IMU_NUNCA;
    }
    std::uint32_t ultimo = s_ultimo_ok_ms;
    std::uint32_t ahora = ahoraMs();
    return (ahora >= ultimo) ? ahora - ultimo : 0;  // si T_imu escribio justo despues de leer el reloj
}

extern "C" bool imu_al_dia(void)
{
    return imu_edad_ms() <= IMU_EDAD_MAX_MS;
}

extern "C" void imu_simular_muda(bool muda)
{
    s_muda = muda;
    s_imu.setMute(muda);
}

extern "C" bool imu_muda(void)
{
    return s_muda;
}

extern "C" void imu_estado(imu_estado_t* e)
{
    Publicado p;
    std::uint32_t s1;
    std::uint32_t s2;
    do {
        s1 = s_pub_seq;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        std::memcpy(&p, &s_pub, sizeof(p));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        s2 = s_pub_seq;
    } while (s1 != s2 || (s1 & 1u));

    std::memset(e, 0, sizeof(*e));
    e->hay = s_hay;
    e->inicio_ok = s_inicio_ok;
    e->muda = s_muda;
    e->puerto = kPuerto;
    e->tx = kRobotElegido.imu_uart.tx;
    e->rx = kRobotElegido.imu_uart.rx;
    e->baudios = kBaudios;
    e->periodo_ms = IMU_PERIODO_MS;
    e->hay_muestra = p.hay_muestra;
    e->primera_ms = p.primera_ms;
    e->edad_ms = imu_edad_ms();
    e->rumbo_gr = p.rumbo_gr;
    e->giro_gr_s = p.giro_gr_s;
    e->sesgo_gr_s = p.sesgo_gr_s;
    e->sesgo_ok = p.sesgo_ok;
    e->quieto = p.quieto;
    e->alabeo_gr = p.alabeo_gr;
    e->cabeceo_gr = p.cabeceo_gr;
    for (int i = 0; i < 3; i++) {
        e->acel_g[i] = p.acel_g[i];
    }
    e->mag_modulo = p.mag_modulo;
    e->marca_us = p.marca_us;
    e->de_id = p.de_id;
    e->hay_estado = p.hay_estado;
    e->temperatura_c = p.temperatura_c;
    e->frecuencia_hz = p.frecuencia_hz;
    e->ciclos = p.cnt.reads;
    e->bytes = p.cnt.bytes;
    e->crudas = p.cnt.raw;
    e->estados = p.cnt.status;
    e->rpy = p.cnt.rpy;
    e->otras = p.cnt.other;
    e->crc_malo = p.cnt.crc_bad;
    e->descartados = p.cnt.discarded;
    e->repetidas = p.cnt.repeated;
    e->huecos = p.cnt.gaps;
    e->reinicios = p.cnt.restarts;
    e->pedidos = p.cnt.requests;
    e->mudas = p.cnt.muted_reads;
    e->ultimo_error = p.ultimo_error ? p.ultimo_error : "";
    e->ultimo_error_ms = p.ultimo_error_ms;
}
