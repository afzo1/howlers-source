// Striker v3 - primitivas de FreeRTOS entre tareas.
//
// Están en C++ para tomar el tamaño de cada elemento de los tipos del
// contrato (striker/types.hpp) cuando ya existen: ImuSample, RangeSample,
// WheelGains, RouteSpec y AutotuneSample. Las demás usan los tipos de
// mensajes.h. Todo es estático: no hay memoria dinámica.
#include <cstdint>
#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mensajes.h"
#include "primitivas.h"
#include "striker/types.hpp"

QueueHandle_t mb_wheel_sp;
QueueHandle_t mb_wheel_state;
QueueHandle_t mb_imu;
QueueHandle_t mb_range;
QueueHandle_t mb_ctrl_cmd;
QueueHandle_t mb_gains;
QueueHandle_t mb_nav_status;
QueueHandle_t mb_ruta;
QueueHandle_t mb_imu_cal;
QueueHandle_t mb_motor_test;
QueueHandle_t q_route;
QueueHandle_t q_cmd;
QueueHandle_t q_storage;
StreamBufferHandle_t sb_autotune;
MessageBufferHandle_t mbuf_telemetry;
EventGroupHandle_t eg_mode;
EventGroupHandle_t eg_system;
SemaphoreHandle_t mx_params;

namespace {

// Memoria de una cola de N elementos del tipo T.
template <typename T, UBaseType_t N>
struct Cola {
    static constexpr UBaseType_t kLargo = N;
    StaticQueue_t control;
    std::uint8_t datos[N * sizeof(T)];
    QueueHandle_t crear() { return xQueueCreateStatic(N, sizeof(T), datos, &control); }
};

Cola<consigna_ruedas_t, 1> s_mb_wheel_sp;
Cola<estado_ruedas_t, 1> s_mb_wheel_state;
Cola<striker::ImuSample, 1> s_mb_imu;
Cola<striker::RangeSample, 1> s_mb_range;
Cola<orden_ctrl_t, 1> s_mb_ctrl_cmd;
Cola<striker::WheelGains, 1> s_mb_gains;
Cola<estado_nav_t, 1> s_mb_nav_status;
Cola<striker::RouteSpec, 1> s_mb_ruta;
Cola<cal_imu_t, 1> s_mb_imu_cal;
Cola<orden_motor_t, 1> s_mb_motor_test;  // pruebas de motor, escalones y ordenes de Teleop, Ruta y Autotune
Cola<striker::RouteSpec, 1> s_q_route;
Cola<comando_t, 8> s_q_cmd;
Cola<pedido_nvs_t, 4> s_q_storage;

// Stream buffer de autotuning: 16 KB; despierta a T_autotune con 100 muestras.
constexpr std::size_t kAutotuneBytes = 16 * 1024;
constexpr std::size_t kAutotuneDisparo = 100 * sizeof(striker::AutotuneSample);
static_assert(kAutotuneDisparo == 6400, "nivel de disparo: 100 muestras de 64 B");
StaticStreamBuffer_t s_sb_autotune_control;
std::uint8_t s_sb_autotune_datos[kAutotuneBytes + 1];

// Message buffer de telemetría: 4 KB, conserva los límites de cada trama.
constexpr std::size_t kTelemetriaBytes = 4 * 1024;
StaticMessageBuffer_t s_mbuf_telemetry_control;
std::uint8_t s_mbuf_telemetry_datos[kTelemetriaBytes + 1];

StaticEventGroup_t s_eg_mode;
StaticEventGroup_t s_eg_system;
StaticSemaphore_t s_mx_params;

void imprimirBuzon(const char* nombre, QueueHandle_t h, const char* de_a, const char* uso)
{
    const bool lleno = (h != nullptr) && uxQueueMessagesWaiting(h) > 0;
    std::printf("  %-15s %-9s %-26s %-12s %s\n", nombre, "buzon", de_a, lleno ? "con dato" : "vacio", uso);
}

void imprimirCola(const char* nombre, QueueHandle_t h, UBaseType_t largo, const char* de_a, const char* uso)
{
    char ocupacion[16];
    std::snprintf(ocupacion, sizeof(ocupacion), "%u de %u", h ? (unsigned)uxQueueMessagesWaiting(h) : 0u,
                  (unsigned)largo);
    std::printf("  %-15s %-9s %-26s %-12s %s\n", nombre, "cola", de_a, ocupacion, uso);
}

}  // namespace

extern "C" void primitivas_crear(void)
{
    mb_wheel_sp = s_mb_wheel_sp.crear();
    mb_wheel_state = s_mb_wheel_state.crear();
    mb_imu = s_mb_imu.crear();
    mb_range = s_mb_range.crear();
    mb_ctrl_cmd = s_mb_ctrl_cmd.crear();
    mb_gains = s_mb_gains.crear();
    mb_nav_status = s_mb_nav_status.crear();
    mb_ruta = s_mb_ruta.crear();
    mb_imu_cal = s_mb_imu_cal.crear();
    mb_motor_test = s_mb_motor_test.crear();
    q_route = s_q_route.crear();
    q_cmd = s_q_cmd.crear();
    q_storage = s_q_storage.crear();
    sb_autotune = xStreamBufferCreateStatic(kAutotuneBytes, kAutotuneDisparo, s_sb_autotune_datos,
                                            &s_sb_autotune_control);
    mbuf_telemetry = xMessageBufferCreateStatic(kTelemetriaBytes, s_mbuf_telemetry_datos, &s_mbuf_telemetry_control);
    eg_mode = xEventGroupCreateStatic(&s_eg_mode);
    eg_system = xEventGroupCreateStatic(&s_eg_system);
    mx_params = xSemaphoreCreateMutexStatic(&s_mx_params);
}

extern "C" bool primitivas_listas(void)
{
    return mb_wheel_sp && mb_wheel_state && mb_imu && mb_range && mb_ctrl_cmd && mb_gains && mb_nav_status && mb_ruta &&
           mb_imu_cal && mb_motor_test && q_route && q_cmd && q_storage && sb_autotune && mbuf_telemetry &&
           eg_mode && eg_system && mx_params;
}

extern "C" void primitivas_imprimir(void)
{
    std::printf("Primitivas de FreeRTOS entre tareas.\n");
    std::printf("'en uso' = ya tiene escritor y lector.\n");
    std::printf("  %-15s %-9s %-26s %-12s %s\n", "nombre", "tipo", "de -> a", "ocupacion", "uso");
    imprimirBuzon("mb_wheel_sp", mb_wheel_sp, "T_nav -> T_ctrl", "en uso (consignas de Teleop y Ruta)");
    imprimirBuzon("mb_wheel_state", mb_wheel_state, "T_ctrl -> T_nav", "en uso (encoders para el estimador)");
    imprimirBuzon("mb_imu", mb_imu, "T_imu -> T_nav", "en uso (rumbo para el estimador)");
    imprimirBuzon("mb_range", mb_range, "T_range -> T_nav", "sin uso: Striker 1 no tiene sensor de distancia");
    imprimirBuzon("mb_ctrl_cmd", mb_ctrl_cmd, "T_supervisor -> T_nav", "en uso (modo y falla)");
    imprimirBuzon("mb_gains", mb_gains, "T_supervisor -> T_ctrl", "en uso (ganancias del PID)");
    imprimirBuzon("mb_nav_status", mb_nav_status, "T_nav -> T_supervisor", "en uso (estado del estimador)");
    imprimirBuzon("mb_ruta", mb_ruta, "T_supervisor -> T_nav", "en uso (ruta pedida)");
    imprimirBuzon("mb_imu_cal", mb_imu_cal, "T_imu -> T_supervisor", "solo Striker 2 (BNO055)");
    imprimirBuzon("mb_motor_test", mb_motor_test, "T_supervisor -> T_ctrl", "en uso (prueba de motores)");
    imprimirCola("q_route", q_route, decltype(s_q_route)::kLargo, "T_supervisor -> T_nav", "sin uso: las rutas van por mb_ruta");
    imprimirCola("q_cmd", q_cmd, decltype(s_q_cmd)::kLargo, "T_net, consola -> T_sup", "en uso (latidos y ordenes)");
    imprimirCola("q_storage", q_storage, decltype(s_q_storage)::kLargo, "T_supervisor -> T_storage",
                 "en uso (pedidos de guardar en NVS)");

    char ocupacion[24];
    std::snprintf(ocupacion, sizeof(ocupacion), "%u B de %u",
                  sb_autotune ? (unsigned)xStreamBufferBytesAvailable(sb_autotune) : 0u, (unsigned)kAutotuneBytes);
    std::printf("  %-15s %-9s %-26s %-12s %s\n", "sb_autotune", "stream", "T_ctrl -> T_autotune", ocupacion,
                "en uso (muestras del autotuning)");
    // Un message buffer es un stream buffer: lo ocupado incluye el largo de cada trama.
    std::snprintf(ocupacion, sizeof(ocupacion), "%u B de %u",
                  mbuf_telemetry ? (unsigned)xStreamBufferBytesAvailable(mbuf_telemetry) : 0u,
                  (unsigned)kTelemetriaBytes);
    std::printf("  %-15s %-9s %-26s %-12s %s\n", "mbuf_telemetry", "mensajes", "T_nav -> T_telemetry", ocupacion,
                "en uso (tramas de 50 Hz)");

    std::printf("  %-15s %-9s %-26s 0x%03lx       %s\n", "eg_mode", "eventos", "T_supervisor -> todas",
                eg_mode ? (unsigned long)xEventGroupGetBits(eg_mode) : 0ul, "en uso (bit del modo y ARMADO)");
    std::printf("  %-15s %-9s %-26s 0x%03lx       %s\n", "eg_system", "eventos", "arranque -> todas",
                eg_system ? (unsigned long)xEventGroupGetBits(eg_system) : 0ul, "en uso (INICIO_LISTO, WIFI_ARRIBA)");

    TaskHandle_t dueno = mx_params ? xSemaphoreGetMutexHolder(mx_params) : nullptr;
    std::printf("  %-15s %-9s %-26s %-12s %s\n", "mx_params", "mutex", "Core 0 (sup, net, consola)",
                dueno ? pcTaskGetName(dueno) : "libre", "en uso (comando params)");
    std::printf("Bits de eg_mode: 0-6 = modo (boot, idle, teleop, ruta, autotune, calibracion, falla), 8 = ARMADO.\n");
    std::printf("Bits de eg_system: 0 = INICIO_LISTO, 1 = WIFI_ARRIBA, 2 = ULP_LISTO, 3 = SENSORES_LISTOS.\n");
}
