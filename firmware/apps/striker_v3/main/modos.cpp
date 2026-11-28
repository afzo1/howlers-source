// Striker v3 - máquina de modos: puente entre el C de la app y modes.hpp.
//
// La decisión de cada transición la toma striker::next(), la misma función
// constexpr que la Entrega 1 verificó con static_assert
// (firmware/components/striker_core/test/verificar_contrato.cpp). Aquí solo
// se traducen los tipos y se explica por qué una orden no cambió el modo.
#include <cstring>

#include "modos.h"
#include "striker/modes.hpp"

using striker::Event;
using striker::Mode;

// Los enum de C deben tener el mismo orden que los de C++.
static_assert(static_cast<int>(Mode::Boot) == MODO_BOOT);
static_assert(static_cast<int>(Mode::Idle) == MODO_IDLE);
static_assert(static_cast<int>(Mode::Teleop) == MODO_TELEOP);
static_assert(static_cast<int>(Mode::Route) == MODO_RUTA);
static_assert(static_cast<int>(Mode::Autotune) == MODO_AUTOTUNE);
static_assert(static_cast<int>(Mode::Calibration) == MODO_CALIBRACION);
static_assert(static_cast<int>(Mode::Fault) == MODO_FALLA);
static_assert(static_cast<int>(Event::InitOk) == EV_INIT_OK);
static_assert(static_cast<int>(Event::InitFailed) == EV_INIT_FALLO);
static_assert(static_cast<int>(Event::CmdTeleop) == EV_CMD_TELEOP);
static_assert(static_cast<int>(Event::CmdRoute) == EV_CMD_RUTA);
static_assert(static_cast<int>(Event::CmdAutotune) == EV_CMD_AUTOTUNE);
static_assert(static_cast<int>(Event::CmdCalibrate) == EV_CMD_CALIBRAR);
static_assert(static_cast<int>(Event::CmdStop) == EV_CMD_PARAR);
static_assert(static_cast<int>(Event::CmdResetFault) == EV_CMD_REARMAR);
static_assert(static_cast<int>(Event::RouteDone) == EV_RUTA_FIN);
static_assert(static_cast<int>(Event::AutotuneDone) == EV_AUTOTUNE_FIN);
static_assert(static_cast<int>(Event::AutotuneFailed) == EV_AUTOTUNE_FALLO);
static_assert(static_cast<int>(Event::CalibrationDone) == EV_CALIBRACION_FIN);
static_assert(static_cast<int>(Event::LinkTimeout) == EV_ENLACE_PERDIDO);
static_assert(static_cast<int>(Event::BatteryCritical) == EV_BATERIA_CRITICA);
static_assert(static_cast<int>(Event::SensorFault) == EV_FALLA_SENSORES);
static_assert(static_cast<int>(Event::ControlOverrun) == EV_DESBORDE_CTRL);
static_assert(static_cast<int>(Event::UlpLost) == EV_ULP_PERDIDO);

namespace {

constexpr const char* kNombres[NUM_MODOS] = {"boot", "idle", "teleop", "ruta", "autotune", "calibracion", "falla"};

striker::Guards aGuards(const guardas_t* g)
{
    striker::Guards r{};
    if (g != nullptr) {
        r.battery_ok = g->bateria_ok;
        r.sensors_ok = g->sensores_ok;
        r.link_ok = g->enlace_ok;
        r.estimator_ready = g->estimador_listo;
        r.fault_cleared = g->falla_resuelta;
    }
    return r;  // sin guardas: todo en false, lo más seguro
}

bool valido(modo_t m)
{
    return m >= MODO_BOOT && m < NUM_MODOS;
}

}  // namespace

extern "C" modo_t modos_siguiente(modo_t m, evento_t e, const guardas_t* g)
{
    if (!valido(m) || e < EV_INIT_OK || e >= NUM_EVENTOS) {
        return MODO_FALLA;
    }
    return static_cast<modo_t>(striker::next(static_cast<Mode>(m), static_cast<Event>(e), aGuards(g)));
}

extern "C" bool modos_armado(modo_t m)
{
    return valido(m) && striker::motorsArmed(static_cast<Mode>(m));
}

extern "C" const char* modos_nombre(modo_t m)
{
    return valido(m) ? kNombres[m] : "?";
}

extern "C" bool modos_desde_nombre(const char* nombre, modo_t* m)
{
    if (nombre == nullptr || m == nullptr) {
        return false;
    }
    for (int i = MODO_IDLE; i <= MODO_CALIBRACION; i++) {
        if (std::strcmp(nombre, kNombres[i]) == 0) {
            *m = static_cast<modo_t>(i);
            return true;
        }
    }
    return false;  // boot y falla no se piden
}

extern "C" evento_t modos_evento_para(modo_t m)
{
    switch (m) {
    case MODO_IDLE:
        return EV_CMD_PARAR;
    case MODO_TELEOP:
        return EV_CMD_TELEOP;
    case MODO_RUTA:
        return EV_CMD_RUTA;
    case MODO_AUTOTUNE:
        return EV_CMD_AUTOTUNE;
    case MODO_CALIBRACION:
        return EV_CMD_CALIBRAR;
    default:
        return NUM_EVENTOS;
    }
}

extern "C" const char* modos_motivo(modo_t m, evento_t e, const guardas_t* g)
{
    if (modos_siguiente(m, e, g) != m) {
        return nullptr;
    }
    const striker::Guards gg = aGuards(g);
    if (m == MODO_BOOT) {
        return "arrancando";
    }
    if (m == MODO_FALLA) {
        if (e == EV_CMD_REARMAR) {
            return gg.fault_cleared ? "bateria baja" : "la causa de la falla sigue presente";
        }
        return "en falla: primero rearmar";
    }
    switch (e) {
    case EV_CMD_TELEOP:
    case EV_CMD_RUTA:
    case EV_CMD_AUTOTUNE:
    case EV_CMD_CALIBRAR:
        if ((e == EV_CMD_TELEOP && m == MODO_TELEOP) || (e == EV_CMD_RUTA && m == MODO_RUTA) ||
            (e == EV_CMD_AUTOTUNE && m == MODO_AUTOTUNE) || (e == EV_CMD_CALIBRAR && m == MODO_CALIBRACION)) {
            return "ya estaba en ese modo";
        }
        if (m != MODO_IDLE) {
            return "solo se puede pedir desde idle";
        }
        if (!gg.link_ok) {
            return "sin latido de la PC";
        }
        if (!gg.battery_ok) {
            return "bateria baja";
        }
        if (e != EV_CMD_CALIBRAR && !gg.sensors_ok) {
            return "sensores no listos";
        }
        if (e == EV_CMD_RUTA && !gg.estimator_ready) {
            return "estimador no listo";
        }
        return "no permitido";
    case EV_CMD_PARAR:
        return (m == MODO_IDLE) ? "ya estaba en idle" : "no aplica en este modo";
    case EV_CMD_REARMAR:
        return "no hay falla que rearmar";
    default:
        return "no aplica en este modo";
    }
}
