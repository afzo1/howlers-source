// Pruebas en la PC del detector de atasco (striker_domain/stall_detector.hpp).
//
// Casos armados a mano y, con datos reales, el bloqueo de la rueda L en la
// guía 11 (sesión 4, pasada 1): la regla anterior no cortaba y esta sí.
// Uso: prueba_stall_detector <datos/atasco_guia11_rueda_l.csv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "striker/types.hpp"
#include "striker_domain/excitation_trajectory.hpp"
#include "striker_domain/pid_ext.hpp"
#include "striker_domain/stall_detector.hpp"

namespace {

int s_fallas = 0;
int s_revisiones = 0;

#define REVISAR(c, ...)                                         \
    do {                                                        \
        s_revisiones++;                                         \
        if (!(c)) {                                             \
            s_fallas++;                                         \
            std::printf("FALLA (%s:%d): ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                           \
            std::printf("\n");                                  \
        }                                                       \
    } while (0)

using striker::StallDetector;

// Configuración de T_ctrl en el autotuning: 1 s, gracia de 50 ms, consigna de 2 rad/s o más.
StallDetector::Config configAutotune()
{
    StallDetector::Config c;
    c.tiempo_ms = 1000;
    c.gracia_ms = 50;
    c.fraccion_salida = 0.95f;
    c.fraccion_consigna = 0.2f;
    c.consigna_min = 2.0f;
    return c;
}

// Pasos hasta el aviso (0 si no avisa en `pasos`), con u, consigna y medida dadas por f(n).
template <typename F>
std::uint32_t pasosHastaAviso(StallDetector& d, float limite, std::uint32_t pasos, F f)
{
    for (std::uint32_t n = 0; n < pasos; n++) {
        float u = 0.0f, r = 0.0f, y = 0.0f;
        f(n, u, r, y);
        if (d.update(u, limite, r, y)) {
            return n + 1;
        }
    }
    return 0;
}

void pruebaCasos()
{
    StallDetector d(configAutotune());
    // Rueda quieta con la salida en el límite: avisa justo al segundo.
    std::uint32_t n = pasosHastaAviso(d, 50.0f, 3000, [](std::uint32_t, float& u, float& r, float& y) {
        u = 50.0f;
        r = 5.0f;
        y = 0.0f;
    });
    REVISAR(n == 1000, "quieta en el limite: aviso en %u ms (esperado 1000)", n);
    REVISAR(d.update(0.0f, 50.0f, 5.0f, 5.0f) && d.tripped(), "despues del aviso sigue avisando hasta reset()");
    d.reset();
    REVISAR(d.count() == 0 && !d.tripped(), "reset() borra la cuenta");

    // El ruido baja la salida a 49,9 % cada pocos ms (lo que pasó en la guía 11): igual avisa.
    n = pasosHastaAviso(d, 50.0f, 3000, [](std::uint32_t k, float& u, float& r, float& y) {
        u = (k % 7 == 0) ? 49.9f : 50.0f;
        r = 4.26f;
        y = (k % 5 == 0) ? 0.12f : -0.05f;
    });
    REVISAR(n == 1000, "con el ruido de la guia 11: aviso en %u ms (esperado 1000)", n);

    // Huecos de 40 ms sin atasco (menos que la gracia): la cuenta sigue.
    d.reset();
    n = pasosHastaAviso(d, 50.0f, 3000, [](std::uint32_t k, float& u, float& r, float& y) {
        u = 50.0f;
        r = 5.0f;
        y = (k % 200 < 160) ? 0.0f : 4.0f;  // 160 ms quieta, 40 ms girando
    });
    REVISAR(n > 1000 && n < 1300, "huecos de 40 ms: aviso en %u ms (esperado entre 1000 y 1300)", n);

    // Un hueco de 60 ms (más que la gracia) vuelve a cero: 600 + 600 ms no avisan.
    d.reset();
    n = pasosHastaAviso(d, 50.0f, 1260, [](std::uint32_t k, float& u, float& r, float& y) {
        u = 50.0f;
        r = 5.0f;
        y = (k >= 600 && k < 660) ? 4.0f : 0.0f;
    });
    REVISAR(n == 0 && d.count() == 600, "hueco de 60 ms: sin aviso y cuenta %u (esperado 600)", d.count());

    // Rueda que sigue la consigna con la salida en el límite: nunca avisa.
    d.reset();
    n = pasosHastaAviso(d, 75.0f, 5000, [](std::uint32_t, float& u, float& r, float& y) {
        u = 75.0f;
        r = 19.7f;
        y = 14.0f;
    });
    REVISAR(n == 0, "rueda al 70 %% de la consigna: no debe avisar (aviso en %u ms)", n);

    // Consigna menor que el mínimo (2 rad/s): no se revisa.
    d.reset();
    n = pasosHastaAviso(d, 50.0f, 5000, [](std::uint32_t, float& u, float& r, float& y) {
        u = -50.0f;
        r = -1.5f;
        y = 0.0f;
    });
    REVISAR(n == 0, "consigna de 1,5 rad/s: no debe avisar (aviso en %u ms)", n);

    // Salida lejos del límite (menos del 95 %): no avisa.
    d.reset();
    n = pasosHastaAviso(d, 50.0f, 5000, [](std::uint32_t, float& u, float& r, float& y) {
        u = 47.0f;
        r = 5.0f;
        y = 0.0f;
    });
    REVISAR(n == 0, "salida al 94 %% del limite: no debe avisar (aviso en %u ms)", n);

    // Consigna negativa y rueda girando al revés: también es atasco.
    d.reset();
    n = pasosHastaAviso(d, 50.0f, 3000, [](std::uint32_t, float& u, float& r, float& y) {
        u = -50.0f;
        r = -8.0f;
        y = 0.5f;
    });
    REVISAR(n == 1000, "consigna negativa y rueda al reves: aviso en %u ms (esperado 1000)", n);
}

// El bloqueo real de la guía 11: la medida de L (del CSV) y su consigna, que es la
// trayectoria del banco a escala 0,5, pasan por el PID de esa pasada (las ganancias
// de la sesión 3) con el límite de 50 %.
void pruebaGuia11(const char* ruta)
{
    std::FILE* f = std::fopen(ruta, "r");
    REVISAR(f != nullptr, "no se pudo abrir %s", ruta);
    if (f == nullptr) {
        return;
    }
    std::vector<float> medida;
    char linea[256];
    while (std::fgets(linea, sizeof(linea), f) != nullptr) {
        if (linea[0] == '#') {
            continue;
        }
        medida.push_back(std::strtof(linea, nullptr));
    }
    std::fclose(f);
    REVISAR(medida.size() == 5600, "el CSV trae %zu filas (esperadas 5600)", medida.size());

    striker::ExcitationTrajectory tray;
    tray.reset(0.5f);
    striker::PidExt pid;
    REVISAR(pid.setGains({2.6395f, 0.00172f, 0.00458f}) == striker::Status::Ok, "ganancias de la sesion 3");
    REVISAR(pid.configure(0.001f, -50.0f, 50.0f) == striker::Status::Ok, "configure del PID");
    pid.reset();
    StallDetector d(configAutotune());
    std::uint32_t aviso_ms = 0;
    std::uint32_t vieja = 0, vieja_max = 0;  // la regla anterior: límite exacto y vuelta a cero
    for (std::size_t k = 0; k < medida.size(); k++) {
        striker::PerWheel<float> sp{};
        REVISAR(tray.step(sp), "la trayectoria termino antes de tiempo");
        const float r = sp[1];  // rueda L
        if (k == 0 || k == 3400 || k == 5200) {
            const float esperado = (k == 0) ? 2.95385f : (k == 3400) ? 4.26351f : -8.52702f;
            REVISAR(std::fabs(r - esperado) < 1e-4f, "consigna de L en %zu ms: %.5f (en el CSV, %.5f)", k,
                    static_cast<double>(r), static_cast<double>(esperado));
        }
        const float y = medida[k];
        const float u = pid.update(r, y);
        if (d.update(u, 50.0f, r, y) && aviso_ms == 0) {
            aviso_ms = static_cast<std::uint32_t>(k + 1);
        }
        const float rs = (r > 0.0f) ? r : -r;
        const float ys = (r > 0.0f) ? y : -y;
        vieja = (rs >= 2.0f && std::fabs(u) >= 50.0f - 0.001f && ys < 0.2f * rs) ? vieja + 1 : 0;
        vieja_max = (vieja > vieja_max) ? vieja : vieja_max;
    }
    REVISAR(aviso_ms >= 3200 && aviso_ms <= 4600,
            "bloqueo de la guia 11: aviso a los %u ms de la pasada (esperado entre 3200 y 4600)", aviso_ms);
    REVISAR(vieja_max < 1000, "la regla anterior tampoco cortaria aqui (llego a %u ms)", vieja_max);
    std::printf("guia 11, rueda L bloqueada: corta a los %.2f s (la regla anterior llegaba a %u ms de 1000)\n",
                aviso_ms / 1000.0, vieja_max);
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::printf("uso: %s <datos/atasco_guia11_rueda_l.csv>\n", argv[0]);
        return 2;
    }
    pruebaCasos();
    pruebaGuia11(argv[1]);
    if (s_fallas) {
        std::printf("stall_detector: %d de %d revisiones FALLARON\n", s_fallas, s_revisiones);
        return 1;
    }
    std::printf("stall_detector: %d revisiones, todas bien\n", s_revisiones);
    return 0;
}
