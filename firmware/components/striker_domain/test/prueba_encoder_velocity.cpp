// Prueba en la PC de striker::EncoderVelocity (P4b). Sin placa:
//   firmware/components/striker_domain/test/probar_en_pc.sh
//
// Simula los AS5600 en el modo 10–90 % (330–2970 mV), muestras cada ~1 ms con
// el tiempo variable que da el ULP (0,75–1,25 ms), ruido del ADC y lecturas
// malas, y revisa ángulo, velocidad, giro acumulado y rechazos.
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "striker_domain/encoder_velocity.hpp"

using striker::EncoderRange;
using striker::EncoderVelocity;
using striker::PerWheel;

namespace {

int g_fallas = 0;

void revisar(bool ok, const char* que)
{
    if (!ok) {
        std::printf("FALLA: %s\n", que);
        g_fallas++;
    }
}

constexpr double kPi = 3.14159265358979323846;
constexpr EncoderRange kRango{330, 2970};

// Tensión del AS5600 para un ángulo del eje (rad), en el modo 10–90 %.
std::uint16_t mvDe(double angulo)
{
    double a = std::fmod(angulo, 2.0 * kPi);
    if (a < 0) {
        a += 2.0 * kPi;
    }
    return static_cast<std::uint16_t>(std::lround(330.0 + a / (2.0 * kPi) * 2640.0));
}

// Generador congruencial: ruido repetible sin <random>.
unsigned g_semilla = 12345u;
double azar()  // [0, 1)
{
    g_semilla = g_semilla * 1103515245u + 12345u;
    return static_cast<double>((g_semilla >> 8) & 0xFFFFFFu) / 16777216.0;
}

EncoderVelocity::Config configBase()
{
    EncoderVelocity::Config c;
    c.range = {{kRango, kRango, kRango}};
    return c;
}

// Gira las 3 ruedas a w0, w1, w2 (rad/s del eje del encoder) durante t_s, con
// ruido uniforme de ±ruido_mv. Devuelve el tiempo total simulado.
double girar(EncoderVelocity& ev, const double w[3], double t_s, double ruido_mv, double ang[3])
{
    double t = 0.0;
    while (t < t_s) {
        const double dt = 0.00075 + 0.0005 * azar();  // 0,75 a 1,25 ms (rondas del ULP)
        t += dt;
        PerWheel<std::uint16_t> mv{};
        for (int i = 0; i < 3; i++) {
            ang[i] += w[i] * dt;
            double v = mvDe(ang[i]) + (2.0 * azar() - 1.0) * ruido_mv;
            mv[static_cast<std::size_t>(i)] = static_cast<std::uint16_t>(v < 0 ? 0 : v);
        }
        ev.update(mv, 0, static_cast<float>(dt));
    }
    return t;
}

void pruebaAngulo()
{
    revisar(std::fabs(EncoderVelocity::angleFromMv(330, kRango)) < 1e-6f, "330 mV = 0 grados");
    revisar(std::fabs(EncoderVelocity::angleFromMv(1650, kRango) - static_cast<float>(kPi)) < 1e-3f,
            "1650 mV = 180 grados");
    revisar(EncoderVelocity::angleFromMv(100, kRango) == 0.0f, "debajo de 10 %: 0 grados");
    revisar(EncoderVelocity::angleFromMv(2970, kRango) == 0.0f, "2970 mV: misma posicion que 0 grados");
    revisar(EncoderVelocity::angleFromMv(3100, kRango) == 0.0f, "arriba de 90 %: 0 grados");
    revisar(EncoderVelocity::angleFromMv(1000, EncoderRange{2000, 2000}) == 0.0f, "rango vacio: 0");
}

void pruebaVelocidadConstante()
{
    EncoderVelocity ev(configBase());
    const double w[3] = {12.7, -12.4, 9.8};  // las del registro al 30 %, la del motor 2 hacia atras
    double ang[3] = {0.3, 4.0, 6.0};
    girar(ev, w, 1.0, 0.0, ang);  // el filtro se asienta (~100 ms de constante de tiempo)
    const double p0[3] = {ev.wheel(0).position_rad, ev.wheel(1).position_rad, ev.wheel(2).position_rad};
    const double t = girar(ev, w, 5.0, 0.0, ang);  // ~10 vueltas: muchos pasos de 359 a 0 grados
    for (std::size_t i = 0; i < 3; i++) {
        const double v = ev.wheel(i).velocity_rad_s;
        const double giro = ev.wheel(i).position_rad - p0[i];
        char texto[96];
        std::snprintf(texto, sizeof(texto), "rueda %zu: velocidad %.3f (esperada %.3f)", i, v, w[i]);
        revisar(std::fabs(v - w[i]) < 0.02 * std::fabs(w[i]), texto);
        std::snprintf(texto, sizeof(texto), "rueda %zu: giro %.3f rad (esperado %.3f)", i, giro, w[i] * t);
        revisar(std::fabs(giro - w[i] * t) < 0.01 * std::fabs(w[i] * t) + 0.01, texto);
        revisar(ev.wheel(i).rejected == 0, "sin rechazos a velocidad constante");
    }
}

void pruebaRuidoEnReposo()
{
    // Ruido del registro del 2026-11-28: 11 a 23 mV de pico a pico en 20 s.
    EncoderVelocity ev(configBase());
    const double w[3] = {0.0, 0.0, 0.0};
    double ang[3] = {2.0, 3.0, 4.0};
    girar(ev, w, 1.0, 6.0, ang);
    double suma2 = 0.0;
    double maximo = 0.0;
    int n = 0;
    double t = 0.0;
    while (t < 10.0) {
        t += girar(ev, w, 0.001, 6.0, ang);
        const double v = ev.wheel(0).velocity_rad_s;
        suma2 += v * v;
        maximo = std::fmax(maximo, std::fabs(v));
        n++;
    }
    const double rms = std::sqrt(suma2 / n);
    std::printf("ruido en reposo con +-6 mV: velocidad RMS %.2f rad/s, maxima %.2f rad/s\n", rms, maximo);
    revisar(rms < 0.4, "ruido en reposo por debajo del criterio del plan (0,4 rad/s)");
    revisar(std::fabs(ev.wheel(0).position_rad) < 0.1, "en reposo el giro acumulado no deriva");
}

void pruebaLecturaMala()
{
    EncoderVelocity ev(configBase());
    const double w[3] = {12.0, 12.0, 12.0};
    double ang[3] = {4.0, 4.0, 4.0};  // tras 1 s, a 3,4 rad: lejos de 0 grados
    girar(ev, w, 1.0, 0.0, ang);
    // Una lectura suelta de 216 mV en la rueda 0 (como la del registro).
    PerWheel<std::uint16_t> mv{{216, mvDe(ang[1] + 0.012), mvDe(ang[2] + 0.012)}};
    for (int i = 0; i < 3; i++) {
        ang[i] += 0.012;
    }
    ev.update(mv, 0, 0.001f);
    girar(ev, w, 0.1, 0.0, ang);
    revisar(ev.wheel(0).rejected >= 1, "la lectura mala se rechaza");
    revisar(std::fabs(ev.wheel(0).velocity_rad_s - 12.0) < 0.3, "la velocidad no se altera");
    revisar(std::fabs(ev.wheel(0).position_rad - ev.wheel(1).position_rad) < 0.02,
            "el giro acumulado no salta");
    revisar(ev.wheel(0).resyncs == 0, "una lectura mala no resincroniza");

    // Lectura marcada como fallida por el ULP: se ignora y su tiempo se suma.
    PerWheel<std::uint16_t> mv2{{0, mvDe(ang[1] + 0.012), mvDe(ang[2] + 0.012)}};
    for (int i = 0; i < 3; i++) {
        ang[i] += 0.012;
    }
    const std::uint32_t r0 = ev.wheel(0).rejected;
    ev.update(mv2, 0x1, 0.001f);
    girar(ev, w, 0.05, 0.0, ang);
    revisar(ev.wheel(0).rejected == r0 + 1, "la lectura invalida se cuenta");
    revisar(std::fabs(ev.wheel(0).velocity_rad_s - 12.0) < 0.3, "sin efecto en la velocidad");
}

void pruebaSignoYReduccion()
{
    EncoderVelocity::Config c = configBase();
    c.sign = {{-1, 1, 1}};
    c.gear_ratio = 16.0f;
    EncoderVelocity ev(c);
    const double w[3] = {160.0, 160.0, 160.0};  // eje del encoder; 10 rad/s en la rueda
    double ang[3] = {0.0, 0.0, 0.0};
    girar(ev, w, 1.0, 0.0, ang);
    revisar(std::fabs(ev.wheel(0).velocity_rad_s + 10.0) < 0.2, "signo -1 invierte la velocidad");
    revisar(std::fabs(ev.wheel(1).velocity_rad_s - 10.0) < 0.2, "reduccion de 16: 160 -> 10 rad/s");
}

void pruebaResincronizar()
{
    // Si el encoder cambia de verdad de golpe (por ejemplo, se reconecta), tras
    // varios rechazos seguidos el angulo se resincroniza y la velocidad sigue.
    EncoderVelocity ev(configBase());
    PerWheel<std::uint16_t> a{{1000, 1000, 1000}};
    PerWheel<std::uint16_t> b{{2500, 1000, 1000}};
    for (int k = 0; k < 50; k++) {
        ev.update(a, 0, 0.001f);
    }
    for (int k = 0; k < 20; k++) {
        ev.update(b, 0, 0.001f);
    }
    revisar(ev.wheel(0).resyncs == 1, "se resincroniza una vez");
    revisar(std::fabs(ev.wheel(0).velocity_rad_s) < 0.01, "y la velocidad queda en 0");
}

}  // namespace

// P6b: tras 15 minutos a ~10 rad/s (~9 000 rad), turns + turn_rad sigue el giro
// real con el error de un paso del ADC; position_rad (float) redondea cada suma.
void pruebaPosicionLarga()
{
    EncoderVelocity ev(configBase());
    const double w[3] = {10.3, -9.7, 7.1};
    double ang[3] = {0.3, 4.0, 6.0};
    girar(ev, w, 0.2, 0.0, ang);
    double a0[3];
    std::int32_t t0[3];
    float r0[3];
    float p0[3];
    for (std::size_t i = 0; i < 3; i++) {
        a0[i] = ang[i];
        t0[i] = ev.wheel(i).turns;
        r0[i] = ev.wheel(i).turn_rad;
        p0[i] = ev.wheel(i).position_rad;
    }
    girar(ev, w, 900.0, 0.0, ang);
    for (std::size_t i = 0; i < 3; i++) {
        const auto& r = ev.wheel(i);
        const double real = ang[i] - a0[i];
        const double vueltas = EncoderVelocity::turnsDelta(r.turns, r.turn_rad, t0[i], r0[i]);
        const double flotante = static_cast<double>(r.position_rad - p0[i]);
        char texto[160];
        std::snprintf(texto, sizeof(texto),
                      "rueda %zu: giro real %.3f rad; con vueltas, error %.4f rad; position_rad, error %.3f rad",
                      i, real, vueltas - real, flotante - real);
        std::printf("%s\n", texto);
        revisar(std::fabs(vueltas - real) < 0.01, texto);
        revisar(r.turn_rad >= 0.0f && r.turn_rad <= 6.2831855f, "turn_rad dentro de una vuelta");
    }
}

int main()
{
    pruebaAngulo();
    pruebaVelocidadConstante();
    pruebaRuidoEnReposo();
    pruebaLecturaMala();
    pruebaSignoYReduccion();
    pruebaResincronizar();
    pruebaPosicionLarga();
    if (g_fallas != 0) {
        std::printf("prueba_encoder_velocity: %d fallas\n", g_fallas);
        return 1;
    }
    std::printf("prueba_encoder_velocity: todo bien\n");
    return 0;
}
