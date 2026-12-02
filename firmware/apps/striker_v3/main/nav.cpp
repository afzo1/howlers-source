/*
 * Striker v3 - navegacion (P6b). Ver nav.h.
 *
 * Todo el estado es de T_nav (Core 1, prioridad 20), salvo:
 * - la ruta preparada (mb_ruta) y s_prep, de T_supervisor;
 * - los pedidos de geometria y de reinicio de la pose (atomicos), de la consola;
 * - s_info, que T_nav publica con un contador (seqlock), sin secciones criticas
 *   que demoren la interrupcion del gptimer del mismo nucleo.
 */
#include "nav.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "encoders.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"
#include "freertos/queue.h"
#include "imu.h"
#include "modos.h"
#include "motores.h"
#include "primitivas.h"
#include "robot.hpp"
#include "striker_domain/angle.hpp"
#include "striker_domain/encoder_velocity.hpp"
#include "striker_domain/omni_kinematics.hpp"
#include "striker_domain/pose_ekf.hpp"
#include "striker_domain/pose_tracker.hpp"
#include "striker_domain/route_trajectory.hpp"
#include "tareas.h"

namespace {

using namespace striker;

constexpr float kAnticipoS = 0.15f;       // prealimentacion adelantada (D42)
constexpr float kAbortaPosM = 0.30f;
constexpr float kAbortaThRad = 0.5236f;   // 30 grados
constexpr std::int64_t kAbortaUs = 500000;
constexpr float kAsentarS = 0.5f;         // despues del final de la referencia
constexpr std::uint32_t kRegMax = 4500;   // 90 s a 50 Hz
constexpr float kPatinMax = 5.0f;         // rad/m: 'nav patinaje' (con 0,35 m/s, 1,75 rad/s)

struct Registro {
    std::uint32_t t_ms;
    float x, y, th, xr, yr, thr;
    float c[3];  // consigna de cada rueda (rad/s)
    float m[3];  // lo que mide el PID de cada rueda (rad/s)
    float u[3];  // salida del PID de cada rueda (%)
    float thi;   // rumbo de la IMU desde el inicio de la ruta (rad)
    float tho;   // rumbo de las ruedas solas (rad)
};

OmniKinematics s_kin;
PoseEkf s_ekf;
RouteTrajectory s_tray;
PoseTracker s_seg;
RouteTrajectory s_prep;  // solo T_supervisor: valida las rutas pedidas
Registro* s_reg = nullptr;
std::uint32_t s_reg_n = 0;

// Giro por patinaje que se resta de la orden (rad/m; robot.cpp, D49): lo lee
// T_nav en cada ciclo y lo cambia la consola ('nav patinaje').
std::atomic<float> s_patin_x{0.0f};
std::atomic<float> s_patin_y{0.0f};

// Prueba de la consigna vencida (P7, 7.5): la consola pide los ms y T_nav deja
// de mandar consignas hasta s_congelar_hasta.
std::atomic<std::uint32_t> s_congelar_ms{0};
std::int64_t s_congelar_hasta = 0;

// Geometria: la usa T_nav; la consola pide cambios.
float s_geo_r = 0.0f;
float s_geo_l = 0.0f;
std::atomic<bool> s_geo_pedida{false};
float s_geo_r_ped = 0.0f;
float s_geo_l_ped = 0.0f;
std::atomic<bool> s_reinicio_pedido{false};

// Lo publicado para la consola.
nav_info_t s_info{};
std::atomic<std::uint32_t> s_info_seq{0};

// Estado de T_nav.
bool s_previo = false;
std::int32_t s_prev_ent[3];
float s_prev_rad[3];
std::int64_t s_t_prev = 0;
float s_giro[3];
float s_xo = 0.0f, s_yo = 0.0f, s_tho = 0.0f;
float s_yaw0 = 0.0f;
bool s_yaw0_ok = false;
float s_th_imu = 0.0f;
std::uint32_t s_reves = 0;        // ciclos seguidos con el giro al reves
std::uint32_t s_reves_total = 0;  // desde el ultimo reinicio de la pose
bool s_en_ruta = false;
std::int64_t s_t0 = 0;
std::int64_t s_t_malo = 0;
std::uint8_t s_fin = NAV_FIN_NINGUNO;
std::uint16_t s_ruta_seq = 0;
float s_sx = 0.0f, s_sy = 0.0f, s_sth = 0.0f, s_maxp = 0.0f, s_maxth = 0.0f;
std::uint32_t s_n = 0;
std::uint32_t s_limitadas = 0;
std::uint32_t s_ciclos = 0;
std::uint32_t s_seq_sp = 0;
std::uint8_t s_modo_prev = 0xFF;
TrajectoryPoint s_ref{};
float s_t_ruta = 0.0f;
std::uint32_t s_tel_seq = 0;
bool s_tel_hay = false;

RouteTrajectory::Limits limitesRuta()
{
    const MotionLimits& m = kRobotElegido.limits;
    RouteTrajectory::Limits l;
    l.max_speed_m_s = m.max_body_m_s;
    l.max_accel_m_s2 = m.max_accel_m_s2;
    l.max_rate_rad_s = m.max_body_rad_s;
    return l;
}

bool configurarCinematica(OmniKinematics& k, float r, float l)
{
    WheelGeometry g = kRobotElegido.geometry;
    g.wheel_radius_m = r;
    g.base_radius_m = l;
    return k.configure(g) == Status::Ok;
}

void reiniciarPose()
{
    s_ekf.reset(Pose2D{});
    s_xo = s_yo = s_tho = 0.0f;
    s_giro[0] = s_giro[1] = s_giro[2] = 0.0f;
    s_yaw0_ok = false;
    s_th_imu = 0.0f;
    s_reves = 0;
    s_reves_total = 0;
}

void terminarRuta(std::uint8_t fin)
{
    s_en_ruta = false;
    s_fin = fin;
}

void publicarInfo(const EstimatorOutput& est, bool odo_ok, bool imu_ok, bool sano)
{
    nav_info_t i{};
    i.hay = true;
    i.cinematica = s_kin.configured();
    i.sano = sano;
    i.odo_ok = odo_ok;
    i.imu_ok = imu_ok;
    i.x = est.pose.x_m;
    i.y = est.pose.y_m;
    i.th = est.pose.theta_rad;
    i.vx = est.twist_body.vx_m_s;
    i.vy = est.twist_body.vy_m_s;
    i.w = est.twist_body.wz_rad_s;
    i.std_pos = est.position_std_m;
    i.std_th = est.heading_std_rad;
    i.x_odo = s_xo;
    i.y_odo = s_yo;
    i.th_odo = s_tho;
    i.th_imu = s_th_imu;
    i.rechazos_imu = s_ekf.yawRejected();
    i.reanclajes = s_ekf.reanchors();
    i.giro_al_reves = s_reves_total;
    for (int k = 0; k < 3; k++) {
        i.giro_rad[k] = s_giro[k];
    }
    i.en_ruta = s_en_ruta;
    i.fin = s_fin;
    i.tipo_ruta = static_cast<std::uint8_t>(s_tray.type());
    i.t_s = s_t_ruta;
    i.dur_s = s_tray.duration_s();
    i.xr = s_ref.pose.x_m;
    i.yr = s_ref.pose.y_m;
    i.thr = s_ref.pose.theta_rad;
    i.ex = s_seg.ex();
    i.ey = s_seg.ey();
    i.eth = s_seg.eth();
    const float n = (s_n > 0) ? static_cast<float>(s_n) : 1.0f;
    i.rms_ex = std::sqrt(s_sx / n);
    i.rms_ey = std::sqrt(s_sy / n);
    i.rms_eth = std::sqrt(s_sth / n);
    i.max_pos = s_maxp;
    i.max_th = s_maxth;
    i.muestras = s_reg_n;
    i.limitadas = s_limitadas;
    i.ciclos = s_ciclos;
    s_info_seq.fetch_add(1, std::memory_order_acq_rel);
    std::memcpy(&s_info, &i, sizeof(i));
    s_info_seq.fetch_add(1, std::memory_order_acq_rel);
}

}  // namespace

extern "C" void nav_iniciar(void)
{
    s_geo_r = kRobotElegido.geometry.wheel_radius_m;
    s_geo_l = kRobotElegido.geometry.base_radius_m;
    s_patin_x.store(kRobotElegido.slip_yaw.yaw_per_m_x, std::memory_order_relaxed);
    s_patin_y.store(kRobotElegido.slip_yaw.yaw_per_m_y, std::memory_order_relaxed);
    configurarCinematica(s_kin, s_geo_r, s_geo_l);
    const RouteTrajectory::Limits l = limitesRuta();
    s_tray.setLimits(l);
    s_prep.setLimits(l);
    PoseTracker::Config c;
    c.max_speed_m_s = kRobotElegido.limits.max_body_m_s;
    c.max_rate_rad_s = kRobotElegido.limits.max_body_rad_s;
    s_seg.configure(c);
    reiniciarPose();
    s_reg = static_cast<Registro*>(heap_caps_malloc(kRegMax * sizeof(Registro), MALLOC_CAP_SPIRAM));
}

extern "C" void nav_ciclo(int64_t liberacion_us)
{
    (void)liberacion_us;
    const std::int64_t ahora = esp_timer_get_time();
    s_ciclos++;
    orden_ctrl_t o{};
    if (xQueuePeek(mb_ctrl_cmd, &o, 0) != pdTRUE) {
        return;  // T_supervisor todavia no publico nada
    }
    const std::uint8_t modo = o.modo;
    const bool moviendo = modo == MODO_TELEOP || modo == MODO_RUTA;

    if (!moviendo && s_geo_pedida.load(std::memory_order_acquire)) {
        s_geo_r = s_geo_r_ped;
        s_geo_l = s_geo_l_ped;
        configurarCinematica(s_kin, s_geo_r, s_geo_l);
        s_geo_pedida.store(false, std::memory_order_release);
    }
    if (!s_en_ruta && s_reinicio_pedido.load(std::memory_order_acquire)) {
        reiniciarPose();
        s_reinicio_pedido.store(false, std::memory_order_release);
    }

    // Odometria: giro de cada rueda desde el ciclo anterior.
    enc_estado_t e;
    encoders_estado(&e);
    const bool odo_ok = e.hay && e.ok;
    PerWheel<float> giro{};
    const bool hay_giro = odo_ok && s_previo;
    if (odo_ok) {
        for (std::size_t i = 0; i < 3; i++) {
            if (s_previo) {
                giro[i] = EncoderVelocity::turnsDelta(e.vueltas_ent[i], e.vuelta_rad[i], s_prev_ent[i], s_prev_rad[i]);
            }
            s_prev_ent[i] = e.vueltas_ent[i];
            s_prev_rad[i] = e.vuelta_rad[i];
        }
    }
    s_previo = odo_ok;
    float dt = (s_t_prev != 0) ? static_cast<float>(ahora - s_t_prev) * 1e-6f : 0.01f;
    s_t_prev = ahora;
    float dx = 0.0f, dy = 0.0f, dth = 0.0f;
    if (hay_giro && s_kin.configured()) {
        s_kin.toBodyDelta(giro, dx, dy, dth);
    }
    for (std::size_t i = 0; i < 3; i++) {
        s_giro[i] += giro[i];
    }
    const float thm = s_tho + 0.5f * dth;
    s_xo += std::cos(thm) * dx - std::sin(thm) * dy;
    s_yo += std::sin(thm) * dx + std::cos(thm) * dy;
    s_tho = wrapPi(s_tho + dth);

    // IMU
    ImuSample imu{};
    const bool imu_ok = imu_al_dia() && xQueuePeek(mb_imu, &imu, 0) == pdTRUE;
    if (imu_ok) {
        if (!s_yaw0_ok) {
            s_yaw0 = imu.yaw_rad;
            s_yaw0_ok = true;
        }
        s_th_imu = wrapPi(imu.yaw_rad - s_yaw0);
    }

    // EKF
    EstimatorInput in{};
    in.dt_s = dt;
    in.odometry_valid = hay_giro && s_kin.configured() && dt > 0.0f;
    if (in.odometry_valid) {
        in.odometry = BodyTwist{dx / dt, dy / dt, dth / dt};
    }
    in.imu_valid = imu_ok;
    in.imu = imu;
    // Giro de las ruedas frente al de la IMU: de signo contrario y los dos
    // claros es un signo mal puesto en la cinematica (drive_sign; guia 12).
    const bool reves = moviendo && in.odometry_valid && imu_ok && std::fabs(in.odometry.wz_rad_s) > 0.5f &&
                       std::fabs(imu.yaw_rate_rad_s) > 0.5f &&
                       ((in.odometry.wz_rad_s > 0.0f) != (imu.yaw_rate_rad_s > 0.0f));
    if (reves) {
        s_reves++;
        s_reves_total++;
    } else {
        s_reves = 0;
    }
    EstimatorOutput est{};
    const Status st = s_ekf.step(in, est);
    const bool sano = st != Status::Fault && est.healthy && s_kin.configured() && odo_ok;

    // Teleop o ruta.
    BodyTwist cmd{};
    bool consignas = false;
    bool registrar = false;
    if (modo == MODO_RUTA) {
        consignas = true;
        if (s_modo_prev != MODO_RUTA) {
            RouteSpec spec;
            const bool hay = xQueueReceive(mb_ruta, &spec, 0) == pdTRUE;
            s_ruta_seq++;
            if (hay && s_kin.configured() && s_tray.load(spec, Pose2D{}) == Status::Ok) {
                reiniciarPose();
                s_ekf.step(in, est);  // pose en cero desde este ciclo
                s_seg.reset();
                s_en_ruta = true;
                s_fin = NAV_FIN_NINGUNO;
                s_t0 = ahora;
                s_t_malo = 0;
                s_sx = s_sy = s_sth = s_maxp = s_maxth = 0.0f;
                s_n = 0;
                s_reg_n = 0;
                s_limitadas = 0;
            } else {
                terminarRuta(NAV_FIN_SIN_RUTA);
            }
        }
        if (s_en_ruta) {
            s_t_ruta = static_cast<float>(ahora - s_t0) * 1e-6f;
            s_tray.referenceAhead(s_t_ruta, kAnticipoS, s_ref);
            cmd = s_seg.command(s_ref, est.pose);
            const float ep = std::hypot(s_seg.ex(), s_seg.ey());
            const float eth = std::fabs(s_seg.eth());
            if (s_t_ruta <= s_tray.duration_s()) {
                s_sx += s_seg.ex() * s_seg.ex();
                s_sy += s_seg.ey() * s_seg.ey();
                s_sth += s_seg.eth() * s_seg.eth();
                s_maxp = std::fmax(s_maxp, ep);
                s_maxth = std::fmax(s_maxth, eth);
                s_n++;
            }
            registrar = s_reg != nullptr && (s_ciclos & 1u) == 0 && s_reg_n < kRegMax;
            if (ep > kAbortaPosM || eth > kAbortaThRad) {
                if (s_t_malo == 0) {
                    s_t_malo = ahora;
                } else if (ahora - s_t_malo >= kAbortaUs) {
                    terminarRuta(NAV_FIN_ERROR);
                }
            } else {
                s_t_malo = 0;
            }
            if (s_en_ruta && !sano) {
                terminarRuta(NAV_FIN_ESTIMADOR);
            }
            if (s_en_ruta && s_reves >= 30) {
                terminarRuta(NAV_FIN_GIRO);
            }
            if (s_en_ruta && s_t_ruta >= s_tray.duration_s() + kAsentarS) {
                terminarRuta(NAV_FIN_TERMINADA);
            }
            if (!s_en_ruta) {
                cmd = BodyTwist{};
            }
        }
    } else {
        s_en_ruta = false;  // si la ruta se corto desde afuera, quedan sus metricas
        if (modo == MODO_TELEOP) {
            consignas = true;
            if (s_modo_prev != MODO_TELEOP) {
                s_limitadas = 0;
            }
            const bool vigente =
                o.vigencia_ms > 0 && (ahora - o.t_us) < static_cast<std::int64_t>(o.vigencia_ms) * 1000;
            if (vigente) {
                cmd = BodyTwist{o.vx_m_s, o.vy_m_s, o.w_rad_s};
            }
        }
    }
    s_modo_prev = modo;
    if (!s_en_ruta) {
        s_ref.pose = est.pose;  // fuera de una ruta, la referencia es la pose
    }

    const std::uint32_t congelar = s_congelar_ms.exchange(0, std::memory_order_relaxed);
    if (congelar > 0) {
        s_congelar_hasta = ahora + static_cast<std::int64_t>(congelar) * 1000;
    }
    if (consignas) {
        // El giro que el robot hara solo al trasladarse, restado de antemano
        // (guia 13); lo que quede lo corrige la parte integral del rumbo.
        cmd = compensateSlipYaw(cmd, s_patin_x.load(std::memory_order_relaxed),
                                s_patin_y.load(std::memory_order_relaxed));
        WheelSpeeds ws;
        s_kin.toWheels(cmd, ws);  // ceros si no hay geometria
        if (OmniKinematics::limitWheels(ws, kRobotElegido.limits.max_wheel_rad_s) < 1.0f) {
            s_limitadas++;
        }
        consigna_ruedas_t sp{};
        for (std::size_t i = 0; i < 3; i++) {
            sp.w_rad_s[i] = ws.rad_s[i];
        }
        sp.seq = ++s_seq_sp;
        sp.t_us = esp_timer_get_time();
        if (ahora >= s_congelar_hasta) {  // congelada: T_ctrl debe vencerla
            xQueueOverwrite(mb_wheel_sp, &sp);
        }
        if (registrar) {
            Registro& r = s_reg[s_reg_n];
            r.t_ms = static_cast<std::uint32_t>((ahora - s_t0) / 1000);
            r.x = est.pose.x_m;
            r.y = est.pose.y_m;
            r.th = est.pose.theta_rad;
            r.xr = s_ref.pose.x_m;
            r.yr = s_ref.pose.y_m;
            r.thr = s_ref.pose.theta_rad;
            r.thi = s_th_imu;
            r.tho = s_tho;
            motores_nav_ruedas(r.m, r.u);  // del ciclo de T_ctrl anterior
            for (std::size_t i = 0; i < 3; i++) {
                r.c[i] = sp.w_rad_s[i];
            }
            s_reg_n++;
        }
    } else {
        s_congelar_hasta = 0;  // la prueba de la consigna vencida es solo para la orden en curso
    }

    estado_nav_t ns{};
    ns.pose[0] = est.pose.x_m;
    ns.pose[1] = est.pose.y_m;
    ns.pose[2] = est.pose.theta_rad;
    ns.error_m = s_en_ruta ? std::hypot(s_seg.ex(), s_seg.ey()) : 0.0f;
    ns.fin_ruta = s_fin;
    ns.estimador_sano = sano ? 1 : 0;
    ns.ruta_seq = s_ruta_seq;
    ns.t_us = ahora;
    xQueueOverwrite(mb_nav_status, &ns);

    // Telemetria: cada 20 ms, o en este ciclo si cambio el modo.
    const bool cambio = !s_tel_hay || o.seq != s_tel_seq;
    if (cambio || (s_ciclos % 2u) == 0) {
        trama_tel_t tr{};
        tr.t_us = ahora;
        tr.modo = o.modo;
        tr.falla = o.falla;
        tr.fin_ruta = s_fin;
        tr.pose[0] = est.pose.x_m;
        tr.pose[1] = est.pose.y_m;
        tr.pose[2] = est.pose.theta_rad;
        tr.pose[3] = s_ref.pose.x_m;
        tr.pose[4] = s_ref.pose.y_m;
        tr.pose[5] = s_ref.pose.theta_rad;
        tr.pose[6] = s_th_imu;  // para separar un giro del robot (los dos) de un patinaje (solo la IMU) o de un salto de la IMU
        tr.pose[7] = s_tho;
        if (xMessageBufferSend(mbuf_telemetry, &tr, sizeof(tr), 0) != sizeof(tr)) {
            g_tel_sin_espacio = g_tel_sin_espacio + 1;  // volatile: sin ++ en C++20
        }
        s_tel_seq = o.seq;
        s_tel_hay = true;
    }
    publicarInfo(est, odo_ok, imu_ok, sano);
}

extern "C" void nav_geometria(float* r_m, float* l_m, bool* ok)
{
    nav_info_t i;
    nav_info(&i);
    *r_m = s_geo_pedida.load(std::memory_order_acquire) ? s_geo_r_ped : s_geo_r;
    *l_m = s_geo_pedida.load(std::memory_order_acquire) ? s_geo_l_ped : s_geo_l;
    *ok = i.hay ? i.cinematica : (*r_m > 0.0f && *l_m > 0.0f);
}

extern "C" bool nav_fijar_geometria(float r_m, float l_m, char* err, size_t cap)
{
    OmniKinematics prueba;
    if (!configurarCinematica(prueba, r_m, l_m)) {
        std::snprintf(err, cap, "geometria no valida (r de 0,5 a 20 cm y L de 2 a 50 cm)");
        return false;
    }
    s_geo_r_ped = r_m;
    s_geo_l_ped = l_m;
    s_geo_pedida.store(true, std::memory_order_release);
    return true;
}

extern "C" void nav_congelar_consignas(std::uint32_t ms)
{
    s_congelar_ms.store(ms < 50 ? 50 : (ms > 1000 ? 1000 : ms), std::memory_order_relaxed);
}

extern "C" void nav_patinaje(float* x_rad_m, float* y_rad_m)
{
    *x_rad_m = s_patin_x.load(std::memory_order_relaxed);
    *y_rad_m = s_patin_y.load(std::memory_order_relaxed);
}

extern "C" bool nav_fijar_patinaje(float x_rad_m, float y_rad_m, char* err, size_t cap)
{
    if (!std::isfinite(x_rad_m) || !std::isfinite(y_rad_m) || std::fabs(x_rad_m) > kPatinMax ||
        std::fabs(y_rad_m) > kPatinMax) {
        std::snprintf(err, cap, "cada coeficiente va de -%.0f a %.0f rad/m", static_cast<double>(kPatinMax),
                      static_cast<double>(kPatinMax));
        return false;
    }
    s_patin_x.store(x_rad_m, std::memory_order_relaxed);
    s_patin_y.store(y_rad_m, std::memory_order_relaxed);
    return true;
}

// Revisa la ruta con los limites del dominio y la deja en mb_ruta para T_nav.
static bool cargar_ruta(const RouteSpec& s, float* duracion_s, char* err, size_t cap)
{
    float r, l;
    bool ok;
    nav_geometria(&r, &l, &ok);
    if (!ok) {
        std::snprintf(err, cap, "geometria sin medir: use 'geometria <r_cm> <L_cm>'");
        return false;
    }
    if (s_prep.load(s, Pose2D{}) != Status::Ok) {
        const RouteTrajectory::Limits& lim = s_prep.limits();
        if (s.type == RouteType::Waypoints) {
            std::snprintf(err, cap,
                          "puntos no validos (el primero (0, 0, 0) en t = 0; t creciente; v <= %.2f m/s; giro <= %.1f "
                          "rad/s; <= %.0f s)",
                          static_cast<double>(lim.max_speed_m_s), static_cast<double>(lim.max_rate_rad_s),
                          static_cast<double>(lim.max_duration_s));
        } else {
            std::snprintf(err, cap,
                          "fuera de los limites (v <= %.2f m/s; recta <= %.1f m; radio %.2f-%.2f m; <= %u vueltas; "
                          "<= %.0f s)",
                          static_cast<double>(lim.max_speed_m_s), static_cast<double>(lim.max_length_m),
                          static_cast<double>(lim.min_radius_m), static_cast<double>(lim.max_radius_m),
                          static_cast<unsigned>(lim.max_laps), static_cast<double>(lim.max_duration_s));
        }
        return false;
    }
    *duracion_s = s_prep.duration_s();
    xQueueOverwrite(mb_ruta, &s);
    return true;
}

extern "C" bool nav_preparar_ruta(ruta_t tipo, float a, float b, float v, float* duracion_s, char* err, size_t cap)
{
    RouteSpec s;
    s.speed_m_s = v;
    switch (tipo) {
    case RUTA_RECTA:
        s.type = RouteType::Line;
        s.length_m = a;
        s.heading_rad = b;
        break;
    case RUTA_CIRCULO_ANTIHORARIO:
    case RUTA_CIRCULO_HORARIO:
    case RUTA_OCHO:
        s.type = (tipo == RUTA_OCHO) ? RouteType::FigureEight : RouteType::Circle;
        s.radius_m = a;
        s.clockwise = (tipo == RUTA_CIRCULO_HORARIO);
        if (!(b >= 1.0f && b <= 255.0f)) {
            std::snprintf(err, cap, "vueltas fuera de rango");
            return false;
        }
        s.laps = static_cast<std::uint8_t>(b);
        break;
    case RUTA_CUADRADO: {
        if (!(a > 0.05f && v > 0.01f)) {
            std::snprintf(err, cap, "lado o velocidad no validos");
            return false;
        }
        const float tl = a / v;
        const float p[5][2] = {{0.0f, 0.0f}, {a, 0.0f}, {a, a}, {0.0f, a}, {0.0f, 0.0f}};
        s.type = RouteType::Waypoints;
        s.num_waypoints = 5;
        for (std::size_t i = 0; i < 5; i++) {
            s.waypoints[i] = Waypoint{p[i][0], p[i][1], 0.0f, tl * static_cast<float>(i)};
        }
        break;
    }
    default:
        std::snprintf(err, cap, "ruta desconocida");
        return false;
    }
    return cargar_ruta(s, duracion_s, err, cap);
}

extern "C" bool nav_preparar_puntos(const float (*pts)[4], int n, float* duracion_s, char* err, size_t cap)
{
    if (n < 2 || n > static_cast<int>(striker::kMaxWaypoints)) {
        std::snprintf(err, cap, "de 2 a %u puntos", static_cast<unsigned>(striker::kMaxWaypoints));
        return false;
    }
    RouteSpec s;
    s.type = RouteType::Waypoints;
    s.num_waypoints = static_cast<std::uint8_t>(n);
    for (int i = 0; i < n; i++) {
        s.waypoints[static_cast<std::size_t>(i)] = Waypoint{pts[i][0], pts[i][1], pts[i][2], pts[i][3]};
    }
    return cargar_ruta(s, duracion_s, err, cap);
}

extern "C" const char* nav_fin_texto(std::uint8_t fin)
{
    static const char* const T[] = {"", "terminada", "error", "estimador", "sin_ruta", "giro"};
    return (fin < sizeof(T) / sizeof(T[0])) ? T[fin] : "?";
}

extern "C" void nav_limites(float* v_max_m_s, float* w_max_rad_s)
{
    *v_max_m_s = kRobotElegido.limits.max_body_m_s;
    *w_max_rad_s = kRobotElegido.limits.max_body_rad_s;
}

extern "C" void nav_reiniciar_pose(void)
{
    s_reinicio_pedido.store(true, std::memory_order_release);
}

extern "C" void nav_info(nav_info_t* i)
{
    std::uint32_t a, b;
    do {
        a = s_info_seq.load(std::memory_order_acquire);
        std::memcpy(i, &s_info, sizeof(*i));
        std::atomic_thread_fence(std::memory_order_acquire);
        b = s_info_seq.load(std::memory_order_acquire);
    } while (a != b || (a & 1u));
}

extern "C" void nav_volcar(void)
{
    nav_info_t i;
    nav_info(&i);
    if (i.en_ruta) {
        std::printf("volcar_ruta: hay una ruta en curso\n");
        return;
    }
    if (s_reg == nullptr) {
        std::printf("volcar_ruta: sin memoria para el registro (PSRAM)\n");
        return;
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    std::printf("ruta,t_ms,x_m,y_m,th_rad,xr_m,yr_m,thr_rad,cR,cL,cB,mR,mL,mB,uR,uL,uB,thi_rad,tho_rad\n");
    for (std::uint32_t k = 0; k < s_reg_n; k++) {
        const Registro& r = s_reg[k];
        std::printf("ruta,%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.4f,%.4f\n",
                    static_cast<unsigned long>(r.t_ms), static_cast<double>(r.x), static_cast<double>(r.y),
                    static_cast<double>(r.th), static_cast<double>(r.xr), static_cast<double>(r.yr),
                    static_cast<double>(r.thr), static_cast<double>(r.c[0]), static_cast<double>(r.c[1]),
                    static_cast<double>(r.c[2]), static_cast<double>(r.m[0]), static_cast<double>(r.m[1]),
                    static_cast<double>(r.m[2]), static_cast<double>(r.u[0]), static_cast<double>(r.u[1]),
                    static_cast<double>(r.u[2]), static_cast<double>(r.thi), static_cast<double>(r.tho));
    }
    std::printf("volcar_ruta: %lu muestras (50 Hz)\n", static_cast<unsigned long>(s_reg_n));
}
