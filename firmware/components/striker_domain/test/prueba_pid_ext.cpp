// Prueba en la PC de PidExt (striker_domain/pid_ext.hpp) contra pid_ext.c del
// banco de autotuning (components/control/pid_lib/autotuning_rnn), compilado
// tal cual: las salidas deben tener los mismos bits, paso a paso.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "striker_domain/pid_ext.hpp"

extern "C" {
#include "pid_ext.h"
}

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

std::uint32_t s_semilla = 20261129u;
float azar(float a, float b)  // uniforme en [a, b]
{
    s_semilla = s_semilla * 1664525u + 1013904223u;
    return a + (b - a) * (static_cast<float>(s_semilla >> 8) / 16777216.0f);
}

bool mismosBits(float a, float b)
{
    return std::memcmp(&a, &b, sizeof(a)) == 0;
}

// Un bloque del banco, configurado como en bench_pid_autotuning/main/control_main.c.
pid_block_handle_t bloqueBanco(float kp, float ki, float kd, float lim)
{
    pid_config_t c;
    std::memset(&c, 0, sizeof(c));
    c.init_param.kp = kp;
    c.init_param.ki = ki;
    c.init_param.kd = kd;
    c.init_param.max_output = lim;
    c.init_param.min_output = -lim;
    c.init_param.set_point = 0.0f;
    c.init_param.cal_type = PID_CAL_TYPE_DISCRETE;
    c.init_param.beta = 0.4f;
    c.init_param.sample_time = 1;  // SAMPLE_TIME del banco
    pid_block_handle_t h = nullptr;
    pid_new_control_block(&c, &h);
    return h;
}

struct Resultado {
    int pasos;
    int distintos;
    int saturados;
};

// Corre los dos con la misma secuencia; la medida sale de un motor de primer
// orden simple (para que el lazo sea realista) más un poco de ruido.
Resultado comparar(float kp, float ki, float kd, float lim, int pasos, bool consignas_azar)
{
    pid_block_handle_t banco = bloqueBanco(kp, ki, kd, lim);
    striker::PidExt mio;
    mio.configure(0.001f, -lim, lim);
    mio.setGains({kp, ki, kd});
    Resultado r{pasos, 0, 0};
    float v = 0.0f;
    float consigna = 0.0f;
    for (int n = 0; n < pasos; n++) {
        if (n % 700 == 0) {
            consigna = consignas_azar ? azar(-20.0f, 20.0f) : ((n / 700) % 2 ? 0.0f : 10.0f);
        }
        const float medida = v + azar(-0.3f, 0.3f);
        float ub = 0.0f;
        pid_update_set_point(banco, consigna);
        pid_compute(banco, medida, &ub);
        const float um = mio.update(consigna, medida);
        if (!mismosBits(ub, um)) {
            r.distintos++;
        }
        if (um == lim || um == -lim) {
            r.saturados++;
        }
        v += 0.001f * (0.42f * ub - v) / 0.08f;  // ~0,42 rad/s por % y 80 ms
    }
    pid_del_control_block(banco);
    return r;
}

void pruebaIgualAlBanco()
{
    // Ganancias del plan (5.1) y del modo clásico del autotuning (plan 5.3), con el
    // límite del banco (±80) y el de v3 (±30).
    const float casos[][4] = {
        {2.7f, 0.0025f, 0.0025f, 80.0f}, {2.5f, 0.002f, 0.003f, 30.0f}, {8.38f, 0.05f, 0.008f, 80.0f},
        {6.53f, 0.08f, 0.013f, 30.0f},   {3.57f, 0.09f, 0.016f, 80.0f}, {0.0f, 0.0f, 0.0f, 80.0f},
    };
    for (const auto& c : casos) {
        Resultado r = comparar(c[0], c[1], c[2], c[3], 20000, false);
        REVISAR(r.distintos == 0, "Kp %.3f Ki %.4f Kd %.4f lim %.0f: %d de %d salidas distintas",
                static_cast<double>(c[0]), static_cast<double>(c[1]), static_cast<double>(c[2]),
                static_cast<double>(c[3]), r.distintos, r.pasos);
    }
    // Ganancias y consignas al azar, también fuera del rango del banco.
    int distintos = 0, saturados = 0, pasos = 0;
    for (int k = 0; k < 50; k++) {
        Resultado r = comparar(azar(0.0f, 20.0f), azar(0.0f, 0.5f), azar(0.0f, 0.1f), azar(5.0f, 100.0f), 4000, true);
        distintos += r.distintos;
        saturados += r.saturados;
        pasos += r.pasos;
    }
    REVISAR(distintos == 0, "al azar: %d de %d salidas distintas", distintos, pasos);
    REVISAR(saturados > 0, "al azar: ninguna salida saturada (la prueba no cubre la saturacion)");
    std::printf("pid_ext: %d pasos al azar con los mismos bits que el banco (%d saturados)\n", pasos, saturados);
}

void pruebaSaturacionYReset()
{
    striker::PidExt p;
    REVISAR(p.configure(0.001f, -30.0f, 30.0f) == striker::Status::Ok, "configure valido rechazado");
    REVISAR(p.setGains({2.7f, 0.0025f, 0.0025f}) == striker::Status::Ok, "ganancias validas rechazadas");
    float u = 0.0f;
    for (int n = 0; n < 50; n++) {
        u = p.update(100.0f, 0.0f);
    }
    REVISAR(u == 30.0f, "saturacion: %f", static_cast<double>(u));
    for (int n = 0; n < 50; n++) {
        u = p.update(-100.0f, 0.0f);
    }
    REVISAR(u == -30.0f, "saturacion negativa: %f", static_cast<double>(u));

    // Tras reset(), igual que un bloque nuevo del banco.
    p.reset();
    pid_block_handle_t banco = bloqueBanco(2.7f, 0.0025f, 0.0025f, 30.0f);
    int distintos = 0;
    for (int n = 0; n < 2000; n++) {
        const float sp = (n < 1000) ? 5.0f : -5.0f;
        const float m = azar(-1.0f, 1.0f);
        float ub = 0.0f;
        pid_update_set_point(banco, sp);
        pid_compute(banco, m, &ub);
        distintos += !mismosBits(ub, p.update(sp, m));
    }
    pid_del_control_block(banco);
    REVISAR(distintos == 0, "despues de reset: %d salidas distintas de un bloque nuevo", distintos);
}

void pruebaArgumentos()
{
    striker::PidExt p;
    REVISAR(p.configure(0.0f, -1.0f, 1.0f) == striker::Status::InvalidArgument, "periodo 0 aceptado");
    REVISAR(p.configure(0.001f, 1.0f, -1.0f) == striker::Status::InvalidArgument, "limites al reves aceptados");
    REVISAR(p.configure(0.001f, -1.0f, std::nanf("")) == striker::Status::InvalidArgument, "limite NaN aceptado");
    REVISAR(p.setGains({-1.0f, 0.0f, 0.0f}) == striker::Status::InvalidArgument, "Kp negativa aceptada");
    REVISAR(p.setGains({1.0f, std::nanf(""), 0.0f}) == striker::Status::InvalidArgument, "Ki NaN aceptada");
    REVISAR(p.setGains({1.0f, 0.0f, INFINITY}) == striker::Status::InvalidArgument, "Kd infinita aceptada");
    // Sin ganancias, la salida es 0.
    REVISAR(p.update(10.0f, 0.0f) == 0.0f, "sin ganancias la salida no es 0");
}

}  // namespace

// Qué hace la forma discreta con las ganancias (README de striker_v3, P5a):
// con un error constante e, la salida salta a ~Kp·e y después sube cada paso
// (2 + βTs)·Ki/β + 4·Kd/Ts por e (= 6·Ki + 4·Kd con β = 0,4 y Ts = 1): Ki y Kd
// suman acción integral. Y a la frecuencia más alta (error que alterna de
// signo) la ganancia es ~Kp: Kd no da acción derivativa.
void pruebaQueHacenLasGanancias()
{
    const striker::PidGains bancos[3] = {{2.4658f, 0.0019f, 0.0019f}, {2.6909f, 0.0033f, 0.0021f},
                                         {2.8562f, 0.0023f, 0.0034f}};
    for (const striker::PidGains& g : bancos) {
        striker::PidExt pid;
        pid.configure(0.001f, -1e6f, 1e6f);
        pid.setGains(g);
        pid.reset();
        const float e = 1.0f;
        const float u0 = pid.update(e, 0.0f);
        REVISAR(std::fabs(u0 - g.kp) < 0.01f * g.kp, "salto inicial ~Kp·e (%.4f frente a %.4f)", (double)u0,
                (double)g.kp);
        float antes = u0;
        float pendiente = 0.0f;
        for (int k = 1; k <= 200; k++) {
            const float u = pid.update(e, 0.0f);
            pendiente = u - antes;
            antes = u;
        }
        const float esperada = 6.0f * g.ki + 4.0f * g.kd;
        REVISAR(std::fabs(pendiente - esperada) < 1e-3f * esperada + 1e-6f,
                "integral por paso %.6f, esperada 6·Ki + 4·Kd = %.6f", (double)pendiente, (double)esperada);

        pid.reset();
        float u = 0.0f;
        for (int k = 0; k < 400; k++) {
            u = pid.update((k & 1) ? -1.0f : 1.0f, 0.0f);
        }
        // Tras el transitorio, la salida alterna con amplitud ~Kp (más la deriva
        // de la parte integral, pequeña con este error de media cero).
        const float u2 = pid.update(1.0f, 0.0f);
        const float amplitud = 0.5f * std::fabs(u2 - u);
        REVISAR(std::fabs(amplitud - g.kp) < 0.01f * g.kp, "ganancia a alta frecuencia ~Kp (%.4f frente a %.4f)",
                (double)amplitud, (double)g.kp);
    }
}

int main()
{
    pruebaIgualAlBanco();
    pruebaSaturacionYReset();
    pruebaArgumentos();
    pruebaQueHacenLasGanancias();
    if (s_fallas) {
        std::printf("pid_ext: %d de %d revisiones FALLARON\n", s_fallas, s_revisiones);
        return 1;
    }
    std::printf("pid_ext: %d revisiones, todas bien (igual que el banco)\n", s_revisiones);
    return 0;
}
