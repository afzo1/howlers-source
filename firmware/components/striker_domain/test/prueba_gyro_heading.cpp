// Prueba en la PC de GyroHeading (striker_domain/gyro_heading.hpp).
//
// Simula la TM151 de Striker 1: muestras a ~90 Hz, sesgo de unas décimas de
// grado por segundo y ruido de ±0,3 grados/s, como en el log de imu_crudo del
// 2026-11-28. Revisa que el sesgo se mida quieto, que un giro de 90 grados dé
// 90, que en reposo no derive, el paso por ±180 grados y los huecos.
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "striker_domain/gyro_heading.hpp"

namespace {

int s_fallas = 0;
int s_revisiones = 0;

#define REVISAR(c, ...)                                     \
    do {                                                    \
        s_revisiones++;                                     \
        if (!(c)) {                                         \
            s_fallas++;                                     \
            std::printf("FALLA (%s:%d): ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                       \
            std::printf("\n");                              \
        }                                                   \
    } while (0)

constexpr float kGrado = 3.14159265358979f / 180.0f;
constexpr float kDt = 1.0f / 90.0f;

std::uint32_t s_semilla = 20261128u;
float ruido(float amplitud)  // uniforme en [-amplitud, amplitud]
{
    s_semilla = s_semilla * 1664525u + 1013904223u;
    return amplitud * (static_cast<float>(s_semilla >> 8) / 8388608.0f - 1.0f);
}

// Alimenta segundos de giro constante (grados/s) con sesgo y ruido.
void alimentar(striker::GyroHeading& h, float giro_gr_s, float segundos, float sesgo_gr_s, float ruido_gr_s)
{
    const int n = static_cast<int>(segundos / kDt + 0.5f);
    for (int i = 0; i < n; i++) {
        h.update((giro_gr_s + sesgo_gr_s + ruido(ruido_gr_s)) * kGrado, kDt);
    }
}

float grados(float rad)
{
    return rad / kGrado;
}

float difGrados(float a, float b)  // a - b, en (-180, 180]
{
    float d = a - b;
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d <= -180.0f) {
        d += 360.0f;
    }
    return d;
}

void pruebaSesgoYGiro()
{
    striker::GyroHeading h;
    const float sesgo = 0.3f;
    alimentar(h, 0.0f, 3.0f, sesgo, 0.3f);
    REVISAR(h.state().bias_ok, "no midio el sesgo en 3 s quieto");
    REVISAR(std::fabs(grados(h.state().bias_rad_s) - sesgo) < 0.05f, "sesgo %.3f grados/s (real %.3f)",
            static_cast<double>(grados(h.state().bias_rad_s)), static_cast<double>(sesgo));
    REVISAR(std::fabs(grados(h.state().yaw_rad)) < 0.2f, "deriva quieto: %.3f grados",
            static_cast<double>(grados(h.state().yaw_rad)));

    // Giro de 90 grados en 3 s, a 30 grados/s, y quieto 10 s.
    alimentar(h, 30.0f, 3.0f, sesgo, 0.3f);
    alimentar(h, 0.0f, 10.0f, sesgo, 0.3f);
    const float tras90 = grados(h.state().yaw_rad);
    REVISAR(std::fabs(tras90 - 90.0f) < 1.0f, "giro de 90: %.2f grados", static_cast<double>(tras90));
    REVISAR(h.state().still, "no se detecto quieto despues del giro");

    // En reposo 60 s: no deriva.
    alimentar(h, 0.0f, 60.0f, sesgo, 0.3f);
    REVISAR(std::fabs(difGrados(grados(h.state().yaw_rad), tras90)) < 0.2f, "deriva en 60 s: %.3f grados",
            static_cast<double>(difGrados(grados(h.state().yaw_rad), tras90)));

    // -135 grados (pasa por 0) y +270 (pasa por ±180).
    alimentar(h, -45.0f, 3.0f, sesgo, 0.3f);
    alimentar(h, 0.0f, 2.0f, sesgo, 0.3f);
    REVISAR(std::fabs(grados(h.state().yaw_rad) - (-45.0f)) < 1.5f, "tras -135: %.2f grados",
            static_cast<double>(grados(h.state().yaw_rad)));
    alimentar(h, 90.0f, 3.0f, sesgo, 0.3f);
    alimentar(h, 0.0f, 2.0f, sesgo, 0.3f);
    const float fin = grados(h.state().yaw_rad);
    REVISAR(std::fabs(difGrados(fin, -135.0f)) < 2.0f && fin >= -180.0f && fin < 180.0f,
            "tras +270: %.2f grados (esperado -135)", static_cast<double>(fin));
    REVISAR(h.state().gaps == 0, "huecos sin haberlos: %lu", static_cast<unsigned long>(h.state().gaps));
}

void pruebaSesgoGrande()
{
    // Un sesgo de 2 grados/s (más que el umbral de quieto) se aprende igual al arrancar.
    striker::GyroHeading h;
    alimentar(h, 0.0f, 3.0f, 2.0f, 0.3f);
    REVISAR(h.state().bias_ok && std::fabs(grados(h.state().bias_rad_s) - 2.0f) < 0.1f,
            "sesgo grande: ok %d, %.3f grados/s", h.state().bias_ok,
            static_cast<double>(grados(h.state().bias_rad_s)));
}

void pruebaHuecos()
{
    striker::GyroHeading h;
    alimentar(h, 0.0f, 2.0f, 0.0f, 0.1f);
    // Girando a 30 grados/s, un hueco de 0,5 s: no se integra (se pierden ~15 grados).
    alimentar(h, 30.0f, 1.0f, 0.0f, 0.0f);
    const float antes = grados(h.state().yaw_rad);
    h.update(30.0f * kGrado, 0.5f);
    REVISAR(h.state().gaps == 1, "hueco no contado: %lu", static_cast<unsigned long>(h.state().gaps));
    REVISAR(std::fabs(grados(h.state().yaw_rad) - antes) < 0.01f, "integro a traves del hueco");
    // dt cero o negativo: tampoco.
    h.update(30.0f * kGrado, 0.0f);
    h.update(30.0f * kGrado, -0.01f);
    REVISAR(h.state().gaps == 3, "dt no positivo no contado como hueco: %lu",
            static_cast<unsigned long>(h.state().gaps));
    // Sigue integrando despues.
    alimentar(h, 30.0f, 1.0f, 0.0f, 0.0f);
    REVISAR(std::fabs(grados(h.state().yaw_rad) - antes - 30.0f) < 0.6f, "despues del hueco: %.2f grados",
            static_cast<double>(grados(h.state().yaw_rad) - antes));
    // Un NaN se ignora.
    const float y = h.state().yaw_rad;
    h.update(std::nanf(""), kDt);
    REVISAR(h.state().yaw_rad == y, "un NaN cambio el rumbo");
}

void pruebaSinSostener()
{
    // Sin hold_when_still, quieto con el sesgo bien medido deriva muy poco.
    striker::GyroHeading::Config c;
    c.hold_when_still = false;
    striker::GyroHeading h(c);
    alimentar(h, 0.0f, 3.0f, 0.2f, 0.3f);
    const float y0 = grados(h.state().yaw_rad);
    alimentar(h, 0.0f, 30.0f, 0.2f, 0.3f);
    REVISAR(std::fabs(grados(h.state().yaw_rad) - y0) < 0.5f, "sin sostener, deriva en 30 s: %.3f grados",
            static_cast<double>(grados(h.state().yaw_rad) - y0));
}

}  // namespace

int main()
{
    pruebaSesgoYGiro();
    pruebaSesgoGrande();
    pruebaHuecos();
    pruebaSinSostener();
    if (s_fallas) {
        std::printf("gyro_heading: %d de %d revisiones FALLARON\n", s_fallas, s_revisiones);
        return 1;
    }
    std::printf("gyro_heading: %d revisiones, todas bien\n", s_revisiones);
    return 0;
}
