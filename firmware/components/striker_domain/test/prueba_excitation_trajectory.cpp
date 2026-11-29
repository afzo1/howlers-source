// Prueba en la PC de ExcitationTrajectory (P5b, D38): la compara con
// mov_calculation.c del banco, compilado tal cual y llamado tres veces por ms
// como lo hacen sus tres tareas de control.
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "striker_domain/excitation_trajectory.hpp"

extern "C" int banco_ms(float sp[3], int* cero);

namespace {

int g_fallas = 0;

void revisar(bool ok, const char* que)
{
    if (!ok) {
        std::printf("FALLA: %s\n", que);
        ++g_fallas;
    }
}

}  // namespace

int main()
{
    striker::ExcitationTrajectory tr;
    tr.reset(1.0f);
    striker::PerWheel<float> sp{};
    float maximo[3] = {0, 0, 0};
    float dif_max = 0.0f;
    int distintos = 0;      // ms con más de 0,1 rad/s de diferencia en alguna rueda (bordes de tramo)
    int ms_banco_fin = -1;  // primer ms en que el banco dice que terminó
    int ms_fin = -1;        // primer ms en que ExcitationTrajectory termina
    int ms_ceros = 0;
    std::uint8_t tramo_anterior = 0;
    int cambios[5] = {0, 0, 0, 0, 0};
    for (int ms = 0; ms < 20000; ms++) {
        float b[3];
        int cero = 0;
        const int fin_banco = banco_ms(b, &cero);
        const bool sigue = tr.step(sp);
        if (fin_banco && ms_banco_fin < 0) {
            ms_banco_fin = ms;
        }
        if (!sigue && ms_fin < 0) {
            ms_fin = ms;
        }
        if (tr.segment() != tramo_anterior && tr.segment() <= 4) {
            cambios[tr.segment()] = ms;
            tramo_anterior = tr.segment();
        }
        if (cero && sigue && tr.segment() == 3) {
            ms_ceros++;  // el banco da una llamada en cero al reiniciar la vuelta
            continue;
        }
        float d = 0.0f;
        for (int i = 0; i < 3; i++) {
            d = std::fmax(d, std::fabs(b[i] - sp[i]));
            maximo[i] = std::fmax(maximo[i], std::fabs(sp[i]));
        }
        if (d > 0.1f) {
            distintos++;
        } else {
            dif_max = std::fmax(dif_max, d);
        }
    }
    std::printf("duracion: %u ms (pasos con consigna hasta el ms %d; el banco termina en el ms %d)\n",
                (unsigned)striker::ExcitationTrajectory::durationMs(), ms_fin, ms_banco_fin);
    std::printf("cambios de tramo en los ms %d, %d, %d y fin en %d\n", cambios[1], cambios[2], cambios[3], cambios[4]);
    std::printf("maximos: R %.2f, L %.2f, B %.2f rad/s\n", (double)maximo[0], (double)maximo[1], (double)maximo[2]);
    std::printf("diferencia con el banco: %.4f rad/s como maximo; %d ms con mas de 0,1 (bordes de tramo); %d ms con "
                "una llamada del circulo en cero en el banco\n",
                (double)dif_max, distintos, ms_ceros);

    revisar(ms_fin == static_cast<int>(striker::ExcitationTrajectory::durationMs()), "durationMs = pasos con consigna");
    revisar(std::abs(ms_fin - ms_banco_fin) <= 3, "termina en el mismo ms que el banco (+-3)");
    // El banco suma el reloj del círculo en float (0,002 por llamada) y sus tres
    // llamadas de cada ms van 2 ms de círculo una detrás de otra: hasta ~0,05 rad/s.
    revisar(dif_max < 0.06f, "igual al banco fuera de los bordes (< 0,06 rad/s)");
    revisar(distintos <= 8, "como mucho 8 ms distintos (bordes de tramo)");
    revisar(std::fabs(maximo[0] - 19.69f) < 0.05f && std::fabs(maximo[1] - 19.69f) < 0.05f &&
                std::fabs(maximo[2] - 19.69f) < 0.05f,
            "maximo de 19,69 rad/s en el circulo");

    // Escala y su rango.
    striker::ExcitationTrajectory a, b;
    a.reset(1.0f);
    b.reset(0.4f);
    striker::PerWheel<float> sa{}, sb{};
    bool proporcional = true;
    for (int ms = 0; ms < 16000; ms++) {
        a.step(sa);
        b.step(sb);
        for (int i = 0; i < 3; i++) {
            if (std::fabs(sb[i] - 0.4f * sa[i]) > 1e-4f) {
                proporcional = false;
            }
        }
    }
    revisar(proporcional, "escala 0,4: consignas por 0,4");
    a.reset(5.0f);
    revisar(a.scale() == 1.0f, "escala mayor que 1 queda en 1");
    a.reset(0.0f);
    revisar(a.scale() == 0.1f, "escala 0 queda en 0,1");
    a.reset(std::nanf(""));
    revisar(a.scale() == 0.1f, "escala NaN queda en 0,1");
    striker::ExcitationTrajectory sin_reset;
    revisar(!sin_reset.step(sa) && sa[0] == 0.0f && sa[1] == 0.0f && sa[2] == 0.0f,
            "sin reset no se mueve");

    if (g_fallas) {
        std::printf("prueba_excitation_trajectory: %d fallas\n", g_fallas);
        return 1;
    }
    std::printf("prueba_excitation_trajectory: todo bien\n");
    return 0;
}
