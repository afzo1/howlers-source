// Experimento en la PC (no es parte de probar_en_pc.sh): el error de rumbo de
// las rutas del plan con las ganancias del rumbo de PoseTracker, cuando las
// ruedas responden con retardo, B empuja menos de lo que gira y las juntas del
// piso tuercen el robot (un giro parasito de +-golpe rad/s durante 150 ms cada
// 0,3-0,6 m). Geometria de Striker 1 (r = 2,75 cm, L = 7,51 cm, drive_sign -1),
// con la cinematica "real" un 2 % y un 8 % distinta. Promedio de 5 corridas.
// Ver docs/striker_v3/pruebas/2026-12-01_p6b_guia12.md (tercera corrida).
//
// Desde la raiz del repositorio:
//   d=firmware/components; g++ -std=c++17 -O2 -I $d/striker_core/include -I $d/striker_domain/include
//       $d/striker_domain/test/experimento_rumbo.cpp $d/striker_domain/src/*.cpp -o experimento_rumbo
//   ./experimento_rumbo
#include <cmath>
#include <cstdio>
#include <random>
#include "striker_domain/omni_kinematics.hpp"
#include "striker_domain/pose_ekf.hpp"
#include "striker_domain/pose_tracker.hpp"
#include "striker_domain/route_trajectory.hpp"
#include "striker_domain/angle.hpp"
using namespace striker;
static std::mt19937 rng(7);
static double gauss() { static std::normal_distribution<double> d(0, 1); return d(rng); }
static float f(double v) { return static_cast<float>(v); }
static WheelGeometry geo(double r, double L) {
    WheelGeometry g; g.wheel_radius_m = f(r); g.base_radius_m = f(L);
    g.wheel_angle_rad = {{-1.04719755f, 1.04719755f, 3.14159265f}}; g.gear_ratio = 1.0f;
    g.motor_sign = {{1,1,1}}; g.encoder_sign = {{1,1,1}}; g.drive_sign = {{-1,-1,-1}}; return g;
}
struct R { double rms_eth, max_eth, rms_pos, max_pos, rms_w; int abort; };
R correr(const RouteSpec& spec, float k, float ki, double trac_b, double golpe, int retardo_ms, double tau, unsigned semilla) {
    rng.seed(semilla);
    OmniKinematics nom, real; nom.configure(geo(0.0275, 0.0751)); real.configure(geo(0.0275 * 1.02, 0.0751 * 0.92));
    RouteTrajectory tray; RouteTrajectory::Limits lim; lim.max_speed_m_s = 0.35f; lim.max_rate_rad_s = 2.0f; tray.setLimits(lim);
    tray.load(spec, Pose2D{});
    PoseEkf ekf; ekf.reset(Pose2D{});
    PoseTracker::Config tc; tc.k_theta = k; tc.ki_theta = ki; tc.max_speed_m_s = 0.35f; tc.max_rate_rad_s = 2.0f;
    PoseTracker seg(tc); EstimatorOutput est{};
    double x = 0, y = 0, th = 0, wz = 0, wr[3] = {0,0,0}, ang[3] = {0,0,0}, angn[3] = {0,0,0};
    float cons[3] = {0,0,0}; static float cola[400][3]; for (auto& c : cola) c[0]=c[1]=c[2]=0; int idx = 0;
    double s_th = 0, mx_th = 0, s_p = 0, mx_p = 0, s_w = 0; int n = 0; double malo = 0; int abort = 0;
    double dist = 0, prox_golpe = 0.15 + 0.3 * std::uniform_real_distribution<double>(0,1)(rng); double golpe_hasta = -1, golpe_w = 0;
    const double T = tray.duration_s();
    for (int ms = 0; ms <= (int)((T + 1.0) * 1000); ms++) {
        const double t = ms * 0.001;
        if (ms % 10 == 0) {
            if (ms > 0) {
                PerWheel<float> giro; for (int i = 0; i < 3; i++) { giro[i] = f(ang[i] - angn[i]); angn[i] = ang[i]; }
                float dx, dy, dth; nom.toBodyDelta(giro, dx, dy, dth);
                EstimatorInput in{}; in.dt_s = 0.01f; in.odometry_valid = true; in.odometry = BodyTwist{dx/0.01f, dy/0.01f, dth/0.01f};
                in.imu_valid = true; in.imu.yaw_rad = wrapPi(f(th + 0.002 * gauss())); in.imu.yaw_rate_rad_s = f(wz + 0.01 * gauss());
                ekf.step(in, est);
            }
            TrajectoryPoint ref; tray.referenceAhead(f(t), 0.15f, ref);
            const BodyTwist cmd = seg.command(ref, est.pose);
            WheelSpeeds ws; nom.toWheels(cmd, ws); OmniKinematics::limitWheels(ws, 12.0f);
            for (int i = 0; i < 3; i++) cons[i] = ws.rad_s[i];
            if (t <= T) {
                const double eth = std::fabs(seg.eth()), ep = std::hypot(seg.ex(), seg.ey());
                s_th += eth * eth; mx_th = std::fmax(mx_th, eth); s_p += ep * ep; mx_p = std::fmax(mx_p, ep); s_w += wz * wz; n++;
                if (ep > 0.30 || eth > 0.5236) malo += 0.01; else malo = 0;
                if (malo >= 0.5 && !abort) abort = 1;
            }
        }
        float ap[3]; for (int i = 0; i < 3; i++) { ap[i] = cola[idx][i]; cola[idx][i] = cons[i]; } idx = (idx + 1) % retardo_ms;
        WheelSpeeds wsr;
        for (int i = 0; i < 3; i++) {
            wr[i] += (ap[i] - wr[i]) * (0.001 / tau); wr[i] = std::fmax(-12.0, std::fmin(12.0, wr[i])); ang[i] += wr[i] * 0.001;
            wsr.rad_s[i] = f(i == 2 ? wr[i] * trac_b : wr[i]);
        }
        BodyTwist b; real.toBody(wsr, b);
        // "junta": cada 0,3-0,6 m, un giro parasito de +-golpe rad/s durante 150 ms
        dist += std::hypot(b.vx_m_s, b.vy_m_s) * 0.001;
        if (golpe > 0 && dist >= prox_golpe) { golpe_hasta = t + 0.15; golpe_w = (gauss() > 0 ? 1 : -1) * golpe; prox_golpe = dist + 0.3 + 0.3 * std::uniform_real_distribution<double>(0,1)(rng); }
        const double wd = (t < golpe_hasta) ? golpe_w : 0.0;
        wz = b.wz_rad_s + wd;
        x += (b.vx_m_s * std::cos(th) - b.vy_m_s * std::sin(th)) * 0.001;
        y += (b.vx_m_s * std::sin(th) + b.vy_m_s * std::cos(th)) * 0.001;
        th += wz * 0.001;
    }
    return R{std::sqrt(s_th / n) * 57.3, mx_th * 57.3, std::sqrt(s_p / n) * 100, mx_p * 100, std::sqrt(s_w / n), abort};
}
int main() {
    RouteSpec recta; recta.type = RouteType::Line; recta.length_m = 1.5f; recta.speed_m_s = 0.3f;
    RouteSpec circ; circ.type = RouteType::Circle; circ.radius_m = 0.5f; circ.laps = 1; circ.speed_m_s = 0.3f;
    RouteSpec ocho; ocho.type = RouteType::FigureEight; ocho.radius_m = 0.4f; ocho.laps = 1; ocho.speed_m_s = 0.25f;
    const RouteSpec* rutas[3] = {&recta, &circ, &ocho}; const char* nom[3] = {"recta 1.5@0.3", "circulo 0.5@0.3", "ocho 0.4@0.25"};
    const float ks[][2] = {{2, 4}, {3, 6}, {4, 8}, {5, 12}, {6, 15}, {8, 20}};
    for (int cfg = 0; cfg < 3; cfg++) {
        const double trac = cfg == 0 ? 0.8 : 0.7, golpe = cfg == 0 ? 0.0 : (cfg == 1 ? 0.8 : 1.5);
        const int ret = 100; const double tau = 0.15;
        std::printf("\n== B al %.0f %%, juntas de %.1f rad/s x 150 ms, retardo %d ms, tau %.2f s ==\n", trac * 100, golpe, ret, tau);
        for (auto& kk : ks) {
            std::printf("k %.0f ki %2.0f:", kk[0], kk[1]);
            for (int r = 0; r < 3; r++) {
                double se = 0, mx = 0, sp = 0, sw = 0; int ab = 0;
                for (unsigned s = 1; s <= 5; s++) { R q = correr(*rutas[r], kk[0], kk[1], trac, golpe, ret, tau, s); se += q.rms_eth; mx = std::fmax(mx, q.max_eth); sp += q.rms_pos; sw += q.rms_w; ab += q.abort; }
                std::printf("  %s eth %4.1f (max %4.1f) pos %3.1f cm w %.2f ab %d |", nom[r], se / 5, mx, sp / 5, sw / 5, ab);
            }
            std::printf("\n");
        }
    }
    // estabilidad: retardo largo (260 ms, reversa) sin perturbaciones
    std::printf("\n== estabilidad: retardo 260 ms, tau 0.2 s, B al 100 %% ==\n");
    for (auto& kk : ks) { R q = correr(circ, kk[0], kk[1], 1.0, 0.0, 260, 0.2, 1); std::printf("k %.0f ki %2.0f: circulo eth %.1f (max %.1f) rms_w %.2f\n", kk[0], kk[1], q.rms_eth, q.max_eth, q.rms_w); }
}
