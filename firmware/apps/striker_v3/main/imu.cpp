// Striker v3 - IMU TM151 para el código en C (P4c). Ver imu.h.
//
// Raíz de composición de la IMU: arma Tm151Imu con los pines del robot
// elegido (robot.cpp), la abre desde app_main y la usa desde T_imu.
#include "imu.h"

#include <cstring>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"
#include "tm151_imu.hpp"

#include "primitivas.h"
#include "robot.hpp"

#ifndef CONFIG_STRIKER_IMU_PERIODO_MS
#define CONFIG_STRIKER_IMU_PERIODO_MS 10
#endif

namespace {

constexpr int kPuerto = 1;                   // UART1 (la UART0 es la consola)
constexpr std::uint32_t kBaudios = 115200;   // la TM151 de Striker 1 (striker_hw_test)
constexpr std::uint32_t kEsperaUs = 8000;    // mide respuestas de más de 5 ms sin pisar el periodo
constexpr std::uint32_t kPeriodoMs = CONFIG_STRIKER_IMU_PERIODO_MS;
constexpr std::uint32_t kEdadMaxMs = kPeriodoMs * 5 / 2;  // 25 ms con 10 ms (Entrega 1, tabla 3.4)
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
    c.response_timeout_us = kEsperaUs;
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
    bool hay_respuesta;
    std::uint32_t primera_ms;
    float rumbo_gr;
    float alabeo_gr;
    float cabeceo_gr;
    float giro_gr_s;
    std::uint32_t marca_us;
    std::uint8_t qos;
    std::uint16_t de_id;
    std::uint32_t pedidos;
    std::uint32_t respuestas;
    std::uint32_t sin_respuesta;
    std::uint32_t incompletas;
    std::uint32_t crc_malo;
    std::uint32_t otras;
    std::uint32_t corridas;
    std::uint32_t repetidas;
    std::uint32_t mudas;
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
    return kPeriodoMs;
}

extern "C" void imu_ciclo(std::int64_t liberacion_us)
{
    if (!s_hay || !s_inicio_ok) {
        return;
    }
    std::int64_t inicio = esp_timer_get_time();
    med_registrar(&g_med_imu_inicio, (inicio > liberacion_us) ? static_cast<std::uint32_t>(inicio - liberacion_us) : 0);

    striker::ImuSample m{};
    striker::Status st = s_imu.read(m);
    const striker::Tm151Transaction& t = s_imu.last();
    s_t.pedidos++;
    if (!t.request_sent) {
        s_t.mudas++;
    }
    if (t.resynced) {
        s_t.corridas++;
    }
    if (st == striker::Status::Ok) {
        s_t.respuestas++;
        if (t.repeated) {
            s_t.repetidas++;
        }
        med_registrar(&g_med_imu_resp, static_cast<std::uint32_t>(t.t_end_us - t.t_request_us));
        xQueueOverwrite(mb_imu, &m);
        s_t.rumbo_gr = t.rpy.rumbo_gr;
        s_t.alabeo_gr = t.rpy.alabeo_gr;
        s_t.cabeceo_gr = t.rpy.cabeceo_gr;
        s_t.giro_gr_s = m.yaw_rate_rad_s * kGradosPorRad;
        s_t.marca_us = t.rpy.marca_us;
        s_t.qos = t.rpy.qos;
        s_t.de_id = t.rpy.de_id;
        std::uint32_t ms = static_cast<std::uint32_t>(t.t_end_us / 1000);
        if (!s_t.hay_respuesta) {
            s_t.hay_respuesta = true;
            s_t.primera_ms = ms;
        }
        s_ultimo_ok_ms = ms;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        s_hay_ok = true;
    } else if (st == striker::Status::Timeout) {
        if (t.bytes == 0) {
            s_t.sin_respuesta++;
            anotarError(t.request_sent ? "sin respuesta" : "sin respuesta (imu muda)");
        } else {
            s_t.incompletas++;
            anotarError("respuesta incompleta");
        }
    } else {
        if (t.frame == TM151_CRC_MALO) {
            s_t.crc_malo++;
            anotarError("CRC malo");
        } else {
            s_t.otras++;
            anotarError((t.frame == TM151_SIN_CABECERA) ? "bytes sin cabecera AA 55" : "otra trama");
        }
    }
    med_registrar(&g_med_imu_cpu, t.cpu_cycles);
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
    return imu_edad_ms() <= kEdadMaxMs;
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
    e->periodo_ms = kPeriodoMs;
    e->espera_ms = kEsperaUs / 1000;
    e->hay_respuesta = p.hay_respuesta;
    e->primera_ms = p.primera_ms;
    e->edad_ms = imu_edad_ms();
    e->rumbo_gr = p.rumbo_gr;
    e->alabeo_gr = p.alabeo_gr;
    e->cabeceo_gr = p.cabeceo_gr;
    e->giro_gr_s = p.giro_gr_s;
    e->marca_us = p.marca_us;
    e->qos = p.qos;
    e->de_id = p.de_id;
    e->pedidos = p.pedidos;
    e->respuestas = p.respuestas;
    e->sin_respuesta = p.sin_respuesta;
    e->incompletas = p.incompletas;
    e->crc_malo = p.crc_malo;
    e->otras = p.otras;
    e->corridas = p.corridas;
    e->repetidas = p.repetidas;
    e->mudas = p.mudas;
    e->ultimo_error = p.ultimo_error ? p.ultimo_error : "";
    e->ultimo_error_ms = p.ultimo_error_ms;
}
