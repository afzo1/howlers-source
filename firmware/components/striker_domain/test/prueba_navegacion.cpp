// Prueba en la PC de la navegación (P6b): cinemática (contra mov_calculation.c
// del banco), EKF, rutas y seguidor, y una simulación en lazo cerrado de las tres
// rutas de la demostración con ruedas lentas y una geometría con errores.
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "striker_domain/angle.hpp"
#include "striker_domain/omni_kinematics.hpp"
#include "striker_domain/pose_ekf.hpp"
#include "striker_domain/pose_tracker.hpp"
#include "striker_domain/route_trajectory.hpp"

extern "C" void cal_lin_to_ang_velocity(float x_velocity, float y_velocity, std::uint8_t vel_selection,
                                        float* wheel_velocity);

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

using namespace striker;

constexpr double kPi = 3.14159265358979323846;

std::uint32_t s_semilla = 12345u;
double azar()  // [0, 1)
{
    s_semilla = s_semilla * 1664525u + 1013904223u;
    return static_cast<double>(s_semilla >> 8) / 16777216.0;
}
double gauss()
{
    const double u = azar() + 1e-12;
    const double v = azar();
    return std::sqrt(-2.0 * std::log(u)) * std::cos(2.0 * kPi * v);
}

float f(double v) { return static_cast<float>(v); }

// Geometría del código viejo: r = 3,25 cm (mov_calculation.h:14), R en −60°, L
// en +60° y B en 180° (mov_calculation.c:102-109, con x al frente). L = 8 cm es
// solo para la prueba: el radio de la base de S1 no está medido.
WheelGeometry geometria(double r = 0.0325, double l = 0.08)
{
    WheelGeometry g;
    g.wheel_radius_m = f(r);
    g.base_radius_m = f(l);
    g.wheel_angle_rad = {{f(-kPi / 3.0), f(kPi / 3.0), f(kPi)}};
    g.drive_sign = {{1, 1, 1}};
    return g;
}

// ---------------------------------------------------------------------------
void pruebaCinematica()
{
    OmniKinematics k;
    WheelSpeeds w;
    k.toWheels(BodyTwist{0.3f, 0.0f, 0.0f}, w);
    REVISAR(w.rad_s[0] == 0.0f && w.rad_s[1] == 0.0f && w.rad_s[2] == 0.0f, "sin configurar: ruedas en cero");
    REVISAR(k.configure(geometria()) == Status::Ok, "geometría del código viejo");

    // Ida y vuelta.
    double peor = 0.0;
    for (int n = 0; n < 2000; n++) {
        const BodyTwist b{f(azar() - 0.5), f(azar() - 0.5), f(6.0 * azar() - 3.0)};
        BodyTwist b2;
        k.toWheels(b, w);
        k.toBody(w, b2);
        peor = std::fmax(peor, std::fabs(b2.vx_m_s - b.vx_m_s));
        peor = std::fmax(peor, std::fabs(b2.vy_m_s - b.vy_m_s));
        peor = std::fmax(peor, 0.08 * std::fabs(b2.wz_rad_s - b.wz_rad_s));
    }
    REVISAR(peor < 1e-5, "inversa y directa devuelven la misma velocidad (peor %.2e)", peor);

    // Casos a mano.
    k.toWheels(BodyTwist{0.0f, 0.0f, 1.0f}, w);
    for (std::size_t i = 0; i < 3; i++) {
        REVISAR(std::fabs(w.rad_s[i] - 0.08f / 0.0325f) < 1e-4f, "giro puro: rueda %zu = L/r (%.4f)", i,
                static_cast<double>(w.rad_s[i]));
    }
    k.toWheels(BodyTwist{0.3f, 0.0f, 0.0f}, w);
    const double e = 0.3 * std::sqrt(3.0) / 2.0 / 0.0325;
    REVISAR(std::fabs(w.rad_s[0] - e) < 1e-3 && std::fabs(w.rad_s[1] + e) < 1e-3 && std::fabs(w.rad_s[2]) < 1e-5,
            "al frente: R = +%.3f, L = −%.3f y B = 0 (dio %.3f %.3f %.3f)", e, e, static_cast<double>(w.rad_s[0]),
            static_cast<double>(w.rad_s[1]), static_cast<double>(w.rad_s[2]));

    // Contra el banco: su marco tiene x a la derecha e y al frente, cm/s, ruedas
    // 0 = L, 1 = B, 2 = R y 3,2 vueltas de encoder por vuelta de rueda (N / 5).
    double peor_banco = 0.0;
    for (int n = 0; n < 500; n++) {
        const float xb = f(60.0 * azar() - 30.0);
        const float yb = f(60.0 * azar() - 30.0);
        k.toWheels(BodyTwist{yb / 100.0f, -xb / 100.0f, 0.0f}, w);
        float banco[3];
        for (std::uint8_t sel = 0; sel < 3; sel++) {
            cal_lin_to_ang_velocity(xb, yb, sel, &banco[sel]);
        }
        const float nuestro[3] = {w.rad_s[1], w.rad_s[2], w.rad_s[0]};  // L, B, R
        for (int i = 0; i < 3; i++) {
            peor_banco = std::fmax(peor_banco, std::fabs(3.2 * nuestro[i] - banco[i]));
        }
    }
    REVISAR(peor_banco < 1e-4, "igual al banco con 3,2 vueltas de encoder por vuelta (peor %.2e rad/s)",
            peor_banco);

    // Desplazamientos: el mismo mapa que las velocidades.
    k.toWheels(BodyTwist{0.01f, -0.02f, 0.05f}, w);
    float dx, dy, dth;
    k.toBodyDelta(w.rad_s, dx, dy, dth);
    REVISAR(std::fabs(dx - 0.01f) < 1e-6f && std::fabs(dy + 0.02f) < 1e-6f && std::fabs(dth - 0.05f) < 1e-5f,
            "toBodyDelta");

    // Límite de rueda.
    WheelSpeeds lim{{{20.0f, -10.0f, 5.0f}}};
    const float fac = OmniKinematics::limitWheels(lim, 12.0f);
    REVISAR(std::fabs(fac - 0.6f) < 1e-6f && std::fabs(lim.rad_s[0] - 12.0f) < 1e-5f &&
                std::fabs(lim.rad_s[1] + 6.0f) < 1e-5f,
            "limitWheels escala las tres por igual");

    // Geometrías malas.
    WheelGeometry g = geometria();
    g.wheel_radius_m = 0.0f;
    REVISAR(k.configure(g) == Status::InvalidArgument && !k.configured(), "r = 0");
    g = geometria(0.0325, 0.0);
    REVISAR(k.configure(g) == Status::InvalidArgument, "L = 0");
    g = geometria();
    g.drive_sign[1] = 0;
    REVISAR(k.configure(g) == Status::InvalidArgument, "signo 0");
    g = geometria();
    g.wheel_angle_rad = {{0.0f, 0.01f, f(kPi)}};
    REVISAR(k.configure(g) == Status::InvalidArgument, "dos ruedas casi en el mismo ángulo");
}

// ---------------------------------------------------------------------------
// EKF con un recorrido simulado: círculo con rumbo fijo, giro en el sitio y recta.
struct ResultadoEkf {
    double err_pos;
    double err_rumbo;
    std::uint32_t rechazos;
    std::uint32_t reanclajes;
    bool sano;
};

ResultadoEkf correrEkf(bool con_imu, bool reinicio_imu)
{
    PoseEkf ekf;
    ekf.reset(Pose2D{});
    double x = 0, y = 0, th = 0, th_reinicio = 0;
    bool reiniciada = false, sano = true;
    EstimatorOutput out{};
    const double dt = 0.01;
    for (int n = 1; n <= 2000; n++) {
        const double t = n * dt;
        double vbx = 0, vby = 0, w = 0;
        if (t < 10.0) {  // círculo de 0,5 m a 0,3 m/s con rumbo fijo
            const double vfx = 0.3 * std::cos(0.6 * t);
            const double vfy = 0.3 * std::sin(0.6 * t);
            vbx = std::cos(th) * vfx + std::sin(th) * vfy;
            vby = -std::sin(th) * vfx + std::cos(th) * vfy;
        } else if (t < 15.0) {
            w = 1.0;  // giro en el sitio
        } else {
            vbx = 0.2;
        }
        for (int m = 0; m < 10; m++) {  // verdad, con pasos finos
            const double h = dt / 10.0;
            x += (vbx * std::cos(th) - vby * std::sin(th)) * h;
            y += (vbx * std::sin(th) + vby * std::cos(th)) * h;
            th += w * h;
        }
        EstimatorInput in{};
        in.dt_s = f(dt);
        in.odometry_valid = true;
        in.odometry.vx_m_s = f(1.02 * vbx + 0.02 * gauss());  // escala 2 % y ruido
        in.odometry.vy_m_s = f(1.02 * vby + 0.02 * gauss());
        in.odometry.wz_rad_s = f(0.95 * w + 0.1 * gauss());   // al girar, patina
        in.imu_valid = con_imu;
        double yaw = th + 1.2 + 0.0005 * t;  // otro cero y una deriva lenta
        if (reinicio_imu && t >= 12.0) {      // la TM151 se reinicia: rumbo desde 0
            if (!reiniciada) {
                reiniciada = true;
                th_reinicio = th;
            }
            yaw = th - th_reinicio;
        }
        in.imu.yaw_rad = wrapPi(f(yaw + 0.003 * gauss()));
        in.imu.yaw_rate_rad_s = f(w + 0.01 * gauss());
        const Status st = ekf.step(in, out);
        sano = sano && st == Status::Ok && out.healthy;
    }
    ResultadoEkf r;
    r.err_pos = std::hypot(static_cast<double>(out.pose.x_m) - x, static_cast<double>(out.pose.y_m) - y);
    r.err_rumbo = std::fabs(static_cast<double>(wrapPi(out.pose.theta_rad - f(th))));
    r.rechazos = ekf.yawRejected();
    r.reanclajes = ekf.reanchors();
    r.sano = sano;
    return r;
}

void pruebaEkf()
{
    const ResultadoEkf con = correrEkf(true, false);
    const ResultadoEkf sin = correrEkf(false, false);
    const ResultadoEkf rein = correrEkf(true, true);
    std::printf("EKF, 20 s (círculo, giro de 5 rad y recta): con IMU %.1f cm y %.2f°; sin IMU %.1f cm y %.2f°; "
                "con reinicio de la IMU %.1f cm y %.2f° (%u rechazos, %u reanclajes)\n",
                100 * con.err_pos, con.err_rumbo * 180 / kPi, 100 * sin.err_pos, sin.err_rumbo * 180 / kPi,
                100 * rein.err_pos, rein.err_rumbo * 180 / kPi, rein.rechazos, rein.reanclajes);
    REVISAR(con.sano && sin.sano && rein.sano, "covarianza válida todo el tiempo");
    REVISAR(con.err_rumbo < 2.0 * kPi / 180, "con IMU, rumbo final dentro de 2°");
    REVISAR(con.err_pos < 0.15, "con IMU, posición final dentro de 15 cm (odometría con 2 %% de escala)");
    REVISAR(sin.err_rumbo > 3.0 * con.err_rumbo, "sin IMU, el patinaje al girar se nota en el rumbo");
    REVISAR(rein.reanclajes == 1 && rein.rechazos >= 10, "el reinicio de la IMU se descarta y se vuelve a referir");
    REVISAR(rein.err_rumbo < 3.0 * kPi / 180, "tras el reinicio de la IMU, rumbo dentro de 3°");

    PoseEkf ekf;
    EstimatorInput in{};
    EstimatorOutput out{};
    in.dt_s = 0.0f;
    REVISAR(ekf.step(in, out) == Status::InvalidArgument, "dt = 0 se rechaza");
    in.dt_s = 0.5f;
    REVISAR(ekf.step(in, out) == Status::InvalidArgument, "dt de 0,5 s se rechaza");
}

// ---------------------------------------------------------------------------
double consistencia(const RouteTrajectory& tr)  // derivada de la pose frente a la velocidad
{
    double peor = 0.0;
    const double h = 1e-3;
    for (double t = 0.01; t < tr.duration_s() - 0.01; t += 0.05) {
        TrajectoryPoint a, b, m;
        tr.reference(f(t), a);
        tr.reference(f(t + h), b);
        tr.reference(f(t + h / 2), m);
        const double vx = (static_cast<double>(b.pose.x_m) - a.pose.x_m) / h;
        const double vy = (static_cast<double>(b.pose.y_m) - a.pose.y_m) / h;
        peor = std::fmax(peor, std::hypot(vx - m.twist_field.vx_m_s, vy - m.twist_field.vy_m_s));
    }
    return peor;
}

RouteSpec recta(float largo, float rumbo, float v)
{
    RouteSpec s;
    s.type = RouteType::Line;
    s.length_m = largo;
    s.heading_rad = rumbo;
    s.speed_m_s = v;
    return s;
}
RouteSpec circulo(float radio, bool horario, std::uint8_t vueltas, float v)
{
    RouteSpec s;
    s.type = RouteType::Circle;
    s.radius_m = radio;
    s.clockwise = horario;
    s.laps = vueltas;
    s.speed_m_s = v;
    return s;
}
RouteSpec ocho(float radio, std::uint8_t vueltas, float v)
{
    RouteSpec s = circulo(radio, false, vueltas, v);
    s.type = RouteType::FigureEight;
    return s;
}
RouteSpec cuadrado()
{
    RouteSpec s;
    s.type = RouteType::Waypoints;
    const float p[5][4] = {{0, 0, 0, 0}, {1, 0, 0, 4}, {1, 1, 0, 8}, {0, 1, 0, 12}, {0, 0, 0, 16}};
    s.num_waypoints = 5;
    for (std::size_t i = 0; i < 5; i++) {
        s.waypoints[i] = Waypoint{p[i][0], p[i][1], p[i][2], p[i][3]};
    }
    return s;
}

void pruebaRutas()
{
    RouteTrajectory tr;
    TrajectoryPoint p;
    REVISAR(tr.reference(0.0f, p) == Status::NotReady, "sin ruta: NotReady");

    REVISAR(tr.load(recta(1.5f, 0.0f, 0.3f), Pose2D{}) == Status::Ok, "recta del plan");
    REVISAR(std::fabs(tr.duration_s() - 5.6f) < 1e-4f, "recta: 1,5/0,3 + 0,3/0,5 = 5,6 s (dio %.4f)",
            static_cast<double>(tr.duration_s()));
    tr.reference(100.0f, p);
    REVISAR(std::fabs(p.pose.x_m - 1.5f) < 1e-4f && std::fabs(p.pose.y_m) < 1e-6f && p.last &&
                p.twist_field.vx_m_s == 0.0f,
            "recta: termina quieta en (1,5; 0)");
    tr.reference(2.0f, p);
    REVISAR(std::fabs(p.twist_field.vx_m_s - 0.3f) < 1e-5f && std::fabs(p.pose.theta_rad) < 1e-6f && !p.last,
            "recta: 0,3 m/s en crucero, rumbo fijo");
    REVISAR(consistencia(tr) < 5e-3, "recta: pose y velocidad coinciden");

    REVISAR(tr.load(recta(1.0f, 0.0f, 0.2f), Pose2D{1.0f, 2.0f, f(kPi / 2)}) == Status::Ok, "recta desde otra pose");
    tr.reference(100.0f, p);
    REVISAR(std::fabs(p.pose.x_m - 1.0f) < 1e-5f && std::fabs(p.pose.y_m - 3.0f) < 1e-5f &&
                std::fabs(p.pose.theta_rad - f(kPi / 2)) < 1e-6f,
            "recta: al frente del robot, en el marco del campo");

    REVISAR(tr.load(circulo(0.5f, false, 1, 0.3f), Pose2D{}) == Status::Ok, "círculo del plan");
    REVISAR(std::fabs(tr.duration_s() - f(kPi / 0.3 + 0.6)) < 1e-3f, "círculo: 11,07 s (dio %.3f)",
            static_cast<double>(tr.duration_s()));
    double peor_r = 0.0;
    for (float t = 0.0f; t <= tr.duration_s(); t += 0.05f) {
        tr.reference(t, p);
        peor_r = std::fmax(peor_r, std::fabs(std::hypot(p.pose.x_m, p.pose.y_m - 0.5f) - 0.5f));
    }
    tr.reference(100.0f, p);
    REVISAR(peor_r < 1e-5 && std::hypot(p.pose.x_m, p.pose.y_m) < 1e-4f,
            "círculo antihorario: centro a la izquierda y vuelve al origen");
    REVISAR(consistencia(tr) < 5e-3, "círculo: pose y velocidad coinciden");
    REVISAR(tr.load(circulo(0.5f, true, 1, 0.3f), Pose2D{}) == Status::Ok, "círculo horario");
    tr.reference(3.0f, p);
    REVISAR(p.pose.y_m < 0.0f, "círculo horario: va por la derecha");

    REVISAR(tr.load(ocho(0.4f, 1, 0.25f), Pose2D{}) == Status::Ok, "ocho del plan");
    const float T = tr.duration_s();
    REVISAR(std::fabs(T - f(4 * kPi * 0.4 / 0.25 + 0.5)) < 1e-3f, "ocho: 20,6 s (dio %.3f)",
            static_cast<double>(T));
    tr.reference(T / 2, p);
    REVISAR(std::hypot(p.pose.x_m, p.pose.y_m) < 1e-4f, "ocho: pasa por el origen a la mitad");
    tr.reference(T / 4, p);
    const bool izquierda = p.pose.y_m > 0.7f;
    tr.reference(3 * T / 4, p);
    REVISAR(izquierda && p.pose.y_m < -0.7f, "ocho: primero a la izquierda y luego a la derecha");
    tr.reference(T, p);
    REVISAR(std::hypot(p.pose.x_m, p.pose.y_m) < 1e-4f && p.last, "ocho: termina en el origen");
    REVISAR(consistencia(tr) < 5e-3, "ocho: pose y velocidad coinciden");

    REVISAR(tr.load(cuadrado(), Pose2D{}) == Status::Ok, "cuadrado por puntos");
    tr.reference(6.0f, p);
    REVISAR(std::fabs(p.pose.x_m - 1.0f) < 1e-5f && std::fabs(p.pose.y_m - 0.5f) < 1e-5f &&
                std::fabs(p.twist_field.vy_m_s - 0.25f) < 1e-5f,
            "cuadrado: a los 6 s en (1; 0,5) hacia +y");
    REVISAR(tr.duration_s() == 16.0f && std::fabs(tr.length_m() - 4.0f) < 1e-5f, "cuadrado: 16 s y 4 m");

    // Pedidos fuera de los límites.
    REVISAR(tr.load(recta(1.0f, 0.0f, 0.8f), Pose2D{}) == Status::InvalidArgument && !tr.loaded(), "v > máx.");
    REVISAR(tr.load(recta(5.0f, 0.0f, 0.3f), Pose2D{}) == Status::InvalidArgument, "recta muy larga");
    REVISAR(tr.load(recta(1.0f, NAN, 0.3f), Pose2D{}) == Status::InvalidArgument, "rumbo NaN");
    REVISAR(tr.load(circulo(0.05f, false, 1, 0.3f), Pose2D{}) == Status::InvalidArgument, "radio chico");
    REVISAR(tr.load(circulo(0.5f, false, 0, 0.3f), Pose2D{}) == Status::InvalidArgument, "0 vueltas");
    RouteSpec c = cuadrado();
    c.waypoints[0].x_m = 0.3f;
    REVISAR(tr.load(c, Pose2D{}) == Status::InvalidArgument, "el primer punto no es el origen");
    c = cuadrado();
    c.waypoints[2].t_s = 3.0f;
    REVISAR(tr.load(c, Pose2D{}) == Status::InvalidArgument, "tiempos que no crecen");
    c = cuadrado();
    c.waypoints[1].t_s = 1.0f;
    REVISAR(tr.load(c, Pose2D{}) == Status::InvalidArgument, "tramo de 1 m en 1 s (más que la máxima)");
}

// ---------------------------------------------------------------------------
// Lazo cerrado: T_nav a 100 Hz (EKF, referencia, seguidor y cinemática) sobre una
// planta a 1 kHz cuyas ruedas siguen la consigna con un retardo, una constante de
// tiempo y un máximo de 12 rad/s, y cuya geometría real tiene r un 2 % más grande
// y L un 5 % más chico que la del firmware. Caso base: 30 ms y 100 ms; el modelo
// de las ruedas (D36) da hasta ~100 ms de arranque, y 260 ms en reversa.
struct Metricas {
    double rms_ex, rms_ey, rms_eth, max_pos;  // estimado frente a la referencia
    double rms_real, max_real;                // real frente a la referencia
};

// Giro propio por patinaje (guía 13): el robot real gira real_x·vx + real_y·vy
// rad/s de más al trasladarse, sin que lo vean las ruedas; el seguidor resta
// comp_x·vx + comp_y·vy de su orden (compensateSlipYaw). Con golpe, además, las
// juntas de las baldosas lo tuercen: ±golpe rad/s durante 150 ms cada 0,3 a
// 0,6 m (como experimento_rumbo.cpp), lo que el modelo no explica.
struct Patinaje {
    double real_x = 0.0, real_y = 0.0;
    float comp_x = 0.0f, comp_y = 0.0f;
    double golpe = 0.0;
    std::uint32_t semilla = 1u;  // de las juntas, aparte del ruido de la IMU
};

Metricas lazoCerrado(const RouteSpec& spec, float anticipo_s, int retardo_ms, double tau_s,
                     double traccion_b = 1.0, float ki_theta = 2.0f, const Patinaje& pat = Patinaje{})
{
    OmniKinematics nominal, real;
    nominal.configure(geometria());
    real.configure(geometria(0.0325 * 1.02, 0.08 * 0.95));
    RouteTrajectory tray;
    tray.load(spec, Pose2D{});
    PoseEkf ekf;
    ekf.reset(Pose2D{});
    PoseTracker::Config tc;
    tc.ki_theta = ki_theta;
    PoseTracker seg(tc);
    EstimatorOutput est{};

    double x = 0, y = 0, th = 0, wz = 0;
    double wr[3] = {0, 0, 0}, ang[3] = {0, 0, 0}, ang_nav[3] = {0, 0, 0};
    float cons[3] = {0, 0, 0};
    float cola[300][3] = {};
    int idx = 0;
    double sx = 0, sy = 0, sth = 0, sreal = 0, max_pos = 0, max_real = 0;
    int n = 0;
    double recorrido = 0, prox_junta = 0.3, junta_hasta = -1, junta_w = 0;
    std::uint32_t lcg = pat.semilla;
    auto azar_junta = [&lcg]() {
        lcg = lcg * 1664525u + 1013904223u;
        return static_cast<double>(lcg >> 8) / 16777216.0;
    };
    const double T = tray.duration_s();
    const int fin = static_cast<int>((T + 1.0) * 1000.0);
    for (int ms = 0; ms <= fin; ms++) {
        const double t = ms * 0.001;
        if (ms % 10 == 0) {
            if (ms > 0) {
                PerWheel<float> giro;
                for (std::size_t i = 0; i < 3; i++) {
                    giro[i] = f(ang[i] - ang_nav[i]);
                    ang_nav[i] = ang[i];
                }
                float dx, dy, dth;
                nominal.toBodyDelta(giro, dx, dy, dth);
                EstimatorInput in{};
                in.dt_s = 0.01f;
                in.odometry_valid = true;
                in.odometry = BodyTwist{dx / 0.01f, dy / 0.01f, dth / 0.01f};
                in.imu_valid = true;
                in.imu.yaw_rad = wrapPi(f(th + 0.5 + 0.003 * gauss()));
                in.imu.yaw_rate_rad_s = f(wz + 0.01 * gauss());
                ekf.step(in, est);
            }
            TrajectoryPoint ref;
            tray.referenceAhead(f(t), anticipo_s, ref);
            const BodyTwist cmd = compensateSlipYaw(seg.command(ref, est.pose), pat.comp_x, pat.comp_y);
            WheelSpeeds ws;
            nominal.toWheels(cmd, ws);
            OmniKinematics::limitWheels(ws, 12.0f);
            for (std::size_t i = 0; i < 3; i++) {
                cons[i] = ws.rad_s[i];
            }
            if (t <= T) {
                const double er = std::hypot(ref.pose.x_m - x, ref.pose.y_m - y);
                sx += static_cast<double>(seg.ex()) * seg.ex();
                sy += static_cast<double>(seg.ey()) * seg.ey();
                sth += static_cast<double>(seg.eth()) * seg.eth();
                sreal += er * er;
                max_pos = std::fmax(max_pos, std::hypot(seg.ex(), seg.ey()));
                max_real = std::fmax(max_real, er);
                n++;
            }
        }
        float aplicada[3];
        for (int i = 0; i < 3; i++) {
            aplicada[i] = cola[idx][i];
            cola[idx][i] = cons[i];
        }
        idx = (idx + 1) % retardo_ms;
        WheelSpeeds wsr;
        for (std::size_t i = 0; i < 3; i++) {
            wr[i] += (aplicada[i] - wr[i]) * (0.001 / tau_s);
            wr[i] = std::fmax(-12.0, std::fmin(12.0, wr[i]));
            ang[i] += wr[i] * 0.001;
            wsr.rad_s[i] = f(i == 2 ? wr[i] * traccion_b : wr[i]);  // B patina: empuja menos
        }
        BodyTwist b;
        real.toBody(wsr, b);
        b.wz_rad_s += f(pat.real_x * b.vx_m_s + pat.real_y * b.vy_m_s);  // lo ve la IMU, no las ruedas
        recorrido += std::hypot(b.vx_m_s, b.vy_m_s) * 0.001;
        if (pat.golpe > 0 && recorrido >= prox_junta) {
            junta_hasta = t + 0.15;
            junta_w = (azar_junta() < 0.5 ? -1.0 : 1.0) * pat.golpe;
            prox_junta = recorrido + 0.3 + 0.3 * azar_junta();
        }
        if (t < junta_hasta) {
            b.wz_rad_s += f(junta_w);
        }
        wz = b.wz_rad_s;
        x += (b.vx_m_s * std::cos(th) - b.vy_m_s * std::sin(th)) * 0.001;
        y += (b.vx_m_s * std::sin(th) + b.vy_m_s * std::cos(th)) * 0.001;
        th += b.wz_rad_s * 0.001;
    }
    Metricas m;
    m.rms_ex = std::sqrt(sx / n);
    m.rms_ey = std::sqrt(sy / n);
    m.rms_eth = std::sqrt(sth / n);
    m.max_pos = max_pos;
    m.rms_real = std::sqrt(sreal / n);
    m.max_real = max_real;
    return m;
}

void pruebaLazoCerrado()
{
    struct Caso {
        const char* nombre;
        RouteSpec spec;
        bool obligatoria;
    };
    const Caso casos[] = {
        {"recta 1,5 m a 0,3 m/s", recta(1.5f, 0.0f, 0.3f), true},
        {"círculo R 0,5 m a 0,3 m/s", circulo(0.5f, false, 1, 0.3f), true},
        {"ocho R 0,4 m a 0,25 m/s", ocho(0.4f, 1, 0.25f), true},
        {"cuadrado de 1 m por puntos", cuadrado(), false},
    };
    const float anticipo = 0.15f;
    for (const Caso& c : casos) {
        const Metricas m = lazoCerrado(c.spec, anticipo, 30, 0.1);
        const Metricas sin_ant = lazoCerrado(c.spec, 0.0f, 30, 0.1);
        const Metricas lenta = lazoCerrado(c.spec, anticipo, 100, 0.15);
        const Metricas reversa = lazoCerrado(c.spec, anticipo, 260, 0.15);
        std::printf("lazo cerrado, %s: estimado frente a referencia RMS ex %.1f cm, ey %.1f cm, eθ %.2f°, "
                    "máx. %.1f cm; real frente a referencia RMS %.1f cm, máx. %.1f cm\n",
                    c.nombre, 100 * m.rms_ex, 100 * m.rms_ey, m.rms_eth * 180 / kPi, 100 * m.max_pos,
                    100 * m.rms_real, 100 * m.max_real);
        std::printf("    máx. estimado: sin anticipo %.1f cm; ruedas de 100 + 150 ms %.1f cm; de 260 + 150 ms %.1f cm\n",
                    100 * sin_ant.max_pos, 100 * lenta.max_pos, 100 * reversa.max_pos);
        if (c.obligatoria) {
            REVISAR(m.rms_ex < 0.03 && m.rms_ey < 0.03 && m.rms_eth < 3 * kPi / 180 && m.max_pos < 0.08,
                    "%s: cumple los valores objetivo del plan (6.6)", c.nombre);
            REVISAR(lenta.max_pos < 0.08, "%s: con ruedas de 100 + 150 ms también", c.nombre);
            REVISAR(m.max_pos < sin_ant.max_pos, "%s: el anticipo reduce el error", c.nombre);
        }
        REVISAR(m.max_real < 0.15 && reversa.max_real < 0.15, "%s: real dentro de 15 cm de la referencia",
                c.nombre);
    }
    // Rueda B que empuja un 20 % menos (patina o llega a su límite; guía 12): la
    // integral del rumbo quita el error que deja la parte proporcional.
    for (const Caso& c : casos) {
        if (c.spec.type == RouteType::Line) {
            continue;
        }
        const Metricas p = lazoCerrado(c.spec, 0.15f, 100, 0.15, 0.8, 0.0f);
        const Metricas pi = lazoCerrado(c.spec, 0.15f, 100, 0.15, 0.8, 4.0f);
        std::printf("    B con 80 %% de tracción: RMS eth solo proporcional %.2f grados; con integral %.2f grados\n",
                    p.rms_eth * 180 / kPi, pi.rms_eth * 180 / kPi);
        REVISAR(pi.rms_eth < 0.6 * p.rms_eth && pi.rms_eth < 3 * kPi / 180,
                "%s: con B patinando, la integral baja el error de rumbo", c.nombre);
    }
}

// Giro propio por patinaje medido en la guía 13 (0,87·vx + 2,36·vy rad/s), con
// ruedas de 100 + 150 ms y las ganancias del robot (k_theta 2, ki_theta 4): la
// prealimentación (compensateSlipYaw) contra la parte integral sola, con el
// modelo exacto y con un 30 % de error en los dos sentidos.
void pruebaPatinaje()
{
    const float kx = 0.87f, ky = 2.36f;
    struct Caso {
        const char* nombre;
        RouteSpec spec;
    };
    const Caso casos[] = {
        {"recta 1,5 m a 0,3 m/s", recta(1.5f, 0.0f, 0.3f)},
        {"recta de lado 1 m a 0,3 m/s", recta(1.0f, static_cast<float>(kPi / 2), 0.3f)},
        {"círculo R 0,5 m a 0,3 m/s", circulo(0.5f, false, 1, 0.3f)},
        {"ocho R 0,4 m a 0,25 m/s", ocho(0.4f, 1, 0.25f)},
    };
    for (const Caso& c : casos) {
        Patinaje pat;
        pat.real_x = kx;
        pat.real_y = ky;
        const Metricas libre = lazoCerrado(c.spec, 0.15f, 100, 0.15, 1.0, 4.0f, pat);
        pat.comp_x = kx;
        pat.comp_y = ky;
        const Metricas con = lazoCerrado(c.spec, 0.15f, 100, 0.15, 1.0, 4.0f, pat);
        pat.comp_x = 0.7f * kx;
        pat.comp_y = 0.7f * ky;
        const Metricas corta = lazoCerrado(c.spec, 0.15f, 100, 0.15, 1.0, 4.0f, pat);
        pat.comp_x = 1.3f * kx;
        pat.comp_y = 1.3f * ky;
        const Metricas larga = lazoCerrado(c.spec, 0.15f, 100, 0.15, 1.0, 4.0f, pat);
        const double g = 180 / kPi;
        std::printf("patinaje, %s: RMS eθ sin compensar %.2f°, compensado %.2f° (modelo −30 %% %.2f°, +30 %% %.2f°); "
                    "compensado RMS ex %.1f cm, ey %.1f cm, máx. %.1f cm\n",
                    c.nombre, g * libre.rms_eth, g * con.rms_eth, g * corta.rms_eth, g * larga.rms_eth,
                    100 * con.rms_ex, 100 * con.rms_ey, 100 * con.max_pos);
        REVISAR(con.rms_eth < 0.5 * libre.rms_eth && con.rms_eth < 3 * kPi / 180,
                "%s: la compensación baja a menos de la mitad el error de rumbo", c.nombre);
        REVISAR(corta.rms_eth < libre.rms_eth && larga.rms_eth < libre.rms_eth,
                "%s: con el modelo un 30 %% corto o largo, también lo baja", c.nombre);
        REVISAR(con.rms_ex < 0.03 && con.rms_ey < 0.03 && con.max_pos < 0.08,
                "%s: compensado, la posición cumple los valores objetivo del plan (6.6)", c.nombre);
    }
    // Con las juntas del piso (lo que el modelo no explica), lo que se puede
    // esperar en el robot: cinco semillas por caso, el promedio del RMS. En la
    // recta al frente, el patinaje mismo endereza el robot (si se tuerce, va un
    // poco de lado y B lo devuelve) y la compensación le quita esa ayuda: queda
    // algo peor. De lado, en el círculo y en el ocho, ese efecto lo tuerce más
    // (yendo hacia atrás, sobre todo) y la compensación gana. Se revisa el total.
    double t_libre = 0, t_con = 0;
    for (const Caso& c : casos) {
        double s_libre = 0, s_con = 0;
        for (std::uint32_t semilla = 1; semilla <= 5; semilla++) {
            Patinaje pat;
            pat.real_x = kx;
            pat.real_y = ky;
            pat.golpe = 0.8;
            pat.semilla = semilla;
            s_semilla = 12345u;  // el mismo ruido de la IMU en las dos corridas
            s_libre += lazoCerrado(c.spec, 0.15f, 100, 0.15, 1.0, 4.0f, pat).rms_eth;
            pat.comp_x = kx;
            pat.comp_y = ky;
            s_semilla = 12345u;
            s_con += lazoCerrado(c.spec, 0.15f, 100, 0.15, 1.0, 4.0f, pat).rms_eth;
        }
        std::printf("patinaje y juntas de 0,8 rad/s x 150 ms, %s: RMS eθ sin compensar %.2f°, compensado %.2f°\n",
                    c.nombre, s_libre / 5 * 180 / kPi, s_con / 5 * 180 / kPi);
        REVISAR(s_con / 5 < 7 * kPi / 180, "%s: con las juntas, compensado, lejos del aborto (30°)", c.nombre);
        t_libre += s_libre;
        t_con += s_con;
    }
    REVISAR(t_con < 0.8 * t_libre, "con las juntas del piso, la compensación baja el error de rumbo de las 4 rutas "
            "(%.2f° frente a %.2f° en promedio)", t_con / 20 * 180 / kPi, t_libre / 20 * 180 / kPi);
    // En un piso sin ese patinaje, compensarlo mete un giro del mismo tamaño
    // que el que quita: por eso 'nav patinaje' lo cambia o lo apaga, y se mide
    // en cada piso. Aun así, la ruta no se acerca al aborto (30 cm o 30°).
    Patinaje solo_comp;
    solo_comp.comp_x = kx;
    solo_comp.comp_y = ky;
    const Metricas m = lazoCerrado(circulo(0.5f, false, 1, 0.3f), 0.15f, 100, 0.15, 1.0, 4.0f, solo_comp);
    std::printf("patinaje: compensando en un piso sin patinaje, círculo RMS eθ %.2f°, máx. %.1f cm\n",
                m.rms_eth * 180 / kPi, 100 * m.max_pos);
    REVISAR(m.rms_eth < 10 * kPi / 180 && m.max_pos < 0.08,
            "compensar un patinaje que no hay deja el círculo lejos del aborto");
}

}  // namespace

int main()
{
    pruebaCinematica();
    pruebaEkf();
    pruebaRutas();
    pruebaLazoCerrado();
    pruebaPatinaje();
    if (s_fallas) {
        std::printf("navegacion: %d de %d revisiones FALLARON\n", s_fallas, s_revisiones);
        return 1;
    }
    std::printf("navegacion: %d revisiones, todas bien\n", s_revisiones);
    return 0;
}
