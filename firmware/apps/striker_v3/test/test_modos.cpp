// Pruebas en la PC del puente C de la máquina de modos (main/modos.cpp).
//
// 1. modos_siguiente() da lo mismo que striker::next() en todos los casos:
//    7 modos × 17 eventos × 32 combinaciones de guardas.
// 2. modos_motivo() explica una orden solo cuando no cambia el modo, y da el
//    motivo correcto en los casos que la consola y la PC van a mostrar.
// 3. Los nombres van y vuelven.
#include <cstdio>
#include <cstring>

#include "modos.h"
#include "striker/modes.hpp"

namespace {

int g_fallas = 0;

#define REVISAR(c)                                                        \
    do {                                                                  \
        if (!(c)) {                                                       \
            std::printf("FALLA %s:%d: %s\n", __FILE__, __LINE__, #c);     \
            g_fallas++;                                                   \
        }                                                                 \
    } while (0)

guardas_t guardas(int bits)
{
    return guardas_t{(bits & 1) != 0, (bits & 2) != 0, (bits & 4) != 0, (bits & 8) != 0, (bits & 16) != 0};
}

bool iguales(const char* a, const char* b)
{
    return a != nullptr && b != nullptr && std::strcmp(a, b) == 0;
}

void comparar_con_next()
{
    for (int m = 0; m < NUM_MODOS; m++) {
        for (int e = 0; e < NUM_EVENTOS; e++) {
            for (int b = 0; b < 32; b++) {
                const guardas_t g = guardas(b);
                const striker::Guards gg{g.bateria_ok, g.sensores_ok, g.enlace_ok, g.estimador_listo,
                                         g.falla_resuelta};
                const modo_t r = modos_siguiente(static_cast<modo_t>(m), static_cast<evento_t>(e), &g);
                const auto esperado =
                    striker::next(static_cast<striker::Mode>(m), static_cast<striker::Event>(e), gg);
                REVISAR(static_cast<int>(r) == static_cast<int>(esperado));
                const char* motivo = modos_motivo(static_cast<modo_t>(m), static_cast<evento_t>(e), &g);
                REVISAR((motivo == nullptr) == (r != static_cast<modo_t>(m)));
                REVISAR(modos_armado(static_cast<modo_t>(m)) == striker::motorsArmed(static_cast<striker::Mode>(m)));
            }
        }
    }
}

void casos_de_la_consola()
{
    const guardas_t todo{true, true, true, true, true};
    guardas_t sin_latido = todo;
    sin_latido.enlace_ok = false;
    guardas_t sin_sensores = todo;
    sin_sensores.sensores_ok = false;
    guardas_t sin_estimador = todo;
    sin_estimador.estimador_listo = false;
    guardas_t falla_viva = todo;
    falla_viva.falla_resuelta = false;

    // El arranque: Boot solo sale con InitOk o InitFailed.
    REVISAR(modos_siguiente(MODO_BOOT, EV_CMD_TELEOP, &todo) == MODO_BOOT);
    REVISAR(iguales(modos_motivo(MODO_BOOT, EV_CMD_TELEOP, &todo), "arrancando"));
    REVISAR(modos_siguiente(MODO_BOOT, EV_INIT_OK, &todo) == MODO_IDLE);
    REVISAR(modos_siguiente(MODO_BOOT, EV_INIT_FALLO, &todo) == MODO_FALLA);

    // Pasar a teleop: latido, sensores y batería.
    REVISAR(modos_siguiente(MODO_IDLE, EV_CMD_TELEOP, &todo) == MODO_TELEOP);
    REVISAR(iguales(modos_motivo(MODO_IDLE, EV_CMD_TELEOP, &sin_latido), "sin latido de la PC"));
    REVISAR(iguales(modos_motivo(MODO_IDLE, EV_CMD_TELEOP, &sin_sensores), "sensores no listos"));
    REVISAR(iguales(modos_motivo(MODO_IDLE, EV_CMD_RUTA, &sin_estimador), "estimador no listo"));
    REVISAR(modos_siguiente(MODO_IDLE, EV_CMD_CALIBRAR, &sin_sensores) == MODO_CALIBRACION);
    REVISAR(iguales(modos_motivo(MODO_TELEOP, EV_CMD_TELEOP, &todo), "ya estaba en ese modo"));
    REVISAR(iguales(modos_motivo(MODO_RUTA, EV_CMD_TELEOP, &todo), "solo se puede pedir desde idle"));

    // Perder el latido detiene cualquier modo armado.
    for (int m = MODO_TELEOP; m <= MODO_CALIBRACION; m++) {
        REVISAR(modos_siguiente(static_cast<modo_t>(m), EV_ENLACE_PERDIDO, &todo) == MODO_IDLE);
    }
    REVISAR(modos_siguiente(MODO_IDLE, EV_ENLACE_PERDIDO, &todo) == MODO_IDLE);

    // Fallas y rearme.
    REVISAR(modos_siguiente(MODO_TELEOP, EV_DESBORDE_CTRL, &todo) == MODO_FALLA);
    REVISAR(modos_siguiente(MODO_IDLE, EV_FALLA_SENSORES, &todo) == MODO_FALLA);
    REVISAR(iguales(modos_motivo(MODO_FALLA, EV_CMD_REARMAR, &falla_viva), "la causa de la falla sigue presente"));
    REVISAR(modos_siguiente(MODO_FALLA, EV_CMD_REARMAR, &todo) == MODO_IDLE);
    REVISAR(iguales(modos_motivo(MODO_FALLA, EV_CMD_TELEOP, &todo), "en falla: primero rearmar"));
    REVISAR(iguales(modos_motivo(MODO_IDLE, EV_CMD_PARAR, &todo), "ya estaba en idle"));
    REVISAR(iguales(modos_motivo(MODO_IDLE, EV_CMD_REARMAR, &todo), "no hay falla que rearmar"));

    // Sin guardas (puntero nulo): lo más seguro, nada se arma.
    REVISAR(modos_siguiente(MODO_IDLE, EV_CMD_TELEOP, nullptr) == MODO_IDLE);
    // Valores fuera de rango: Falla.
    REVISAR(modos_siguiente(static_cast<modo_t>(42), EV_CMD_PARAR, &todo) == MODO_FALLA);
    REVISAR(modos_siguiente(MODO_IDLE, static_cast<evento_t>(99), &todo) == MODO_FALLA);
}

void casos_de_nombres()
{
    const char* pedibles[] = {"idle", "teleop", "ruta", "autotune", "calibracion"};
    for (const char* n : pedibles) {
        modo_t m = MODO_FALLA;
        REVISAR(modos_desde_nombre(n, &m));
        REVISAR(iguales(modos_nombre(m), n));
        REVISAR(modos_evento_para(m) != NUM_EVENTOS);
    }
    modo_t m = MODO_IDLE;
    REVISAR(!modos_desde_nombre("falla", &m));
    REVISAR(!modos_desde_nombre("boot", &m));
    REVISAR(!modos_desde_nombre("Teleop", &m));
    REVISAR(!modos_desde_nombre(nullptr, &m));
    REVISAR(modos_evento_para(MODO_FALLA) == NUM_EVENTOS);
    REVISAR(modos_evento_para(MODO_BOOT) == NUM_EVENTOS);
    REVISAR(modos_evento_para(MODO_IDLE) == EV_CMD_PARAR);
    REVISAR(iguales(modos_nombre(static_cast<modo_t>(42)), "?"));
}

}  // namespace

int main()
{
    comparar_con_next();
    casos_de_la_consola();
    casos_de_nombres();
    if (g_fallas != 0) {
        std::printf("test_modos: %d fallas\n", g_fallas);
        return 1;
    }
    std::printf("test_modos: todo bien (7 modos x 17 eventos x 32 guardas)\n");
    return 0;
}
