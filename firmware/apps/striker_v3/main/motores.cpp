// Striker v3 - motores para el código en C (P4a). Ver motores.h.
//
// Raíz de composición de los motores: crea el objeto EscMotors del robot
// elegido (robot.cpp) y lo usa a través de su tipo concreto (clase final), así
// que las llamadas del lazo de T_ctrl son directas y quedan en IRAM.
#include "motores.h"

#include <cstring>

#include "esc_motors.hpp"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "sdkconfig.h"

#include "primitivas.h"
#include "robot.hpp"

using striker::Status;

namespace {

striker::EscMotors s_motores{kRobotElegido};
bool s_inicio_ok = true;
Status s_error = Status::Ok;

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
    if (!s_motores.ready()) {
        return;
    }
    orden_motor_t orden;
    const bool hay = xQueuePeek(mb_motor_test, &orden, 0) == pdTRUE;
    float pct[3];
    s_prueba_seq = s_prueba_seq + 1;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    prueba_motor_paso(&s_prueba, hay ? &orden : nullptr, s_motores.armed(), ahora_ms, pct);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    s_prueba_seq = s_prueba_seq + 1;
    publicar();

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
        return "detenido por T_ctrl (activaciones perdidas)";
    default:
        return "";
    }
}
