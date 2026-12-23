#include "striker_domain/route_trajectory.hpp"

#include <cmath>

#include "striker_domain/angle.hpp"

namespace striker {

namespace {
inline bool enRango(float v, float lo, float hi) noexcept
{
    return std::isfinite(v) && v >= lo && v <= hi;
}
}  // namespace

Status RouteTrajectory::load(const RouteSpec& spec, const Pose2D& start) noexcept
{
    cargada_ = false;
    if (!std::isfinite(start.x_m) || !std::isfinite(start.y_m) || !std::isfinite(start.theta_rad) ||
        !(lim_.max_accel_m_s2 > 0.0f)) {
        return Status::InvalidArgument;
    }
    tipo_ = spec.type;
    inicio_ = start;
    inicio_.theta_rad = wrapPi(start.theta_rad);
    acel_ = lim_.max_accel_m_s2;

    if (tipo_ == RouteType::Waypoints) {
        const std::uint8_t n = spec.num_waypoints;
        if (n < 2 || n > kMaxWaypoints) {
            return Status::InvalidArgument;
        }
        const Waypoint& p0 = spec.waypoints[0];
        if (!(std::fabs(p0.t_s) < 1e-6f) || !(std::hypot(p0.x_m, p0.y_m) < 0.005f) ||
            !(std::fabs(wrapPi(p0.theta_rad)) < 0.01f)) {
            return Status::InvalidArgument;  // el primer punto es el robot al empezar
        }
        float largo = 0.0f;
        for (std::size_t i = 0; i < n; i++) {
            const Waypoint& p = spec.waypoints[i];
            if (!std::isfinite(p.x_m) || !std::isfinite(p.y_m) || !std::isfinite(p.theta_rad) ||
                !(std::hypot(p.x_m, p.y_m) <= lim_.max_length_m)) {
                return Status::InvalidArgument;
            }
            if (i == 0) {
                continue;
            }
            const Waypoint& q = spec.waypoints[i - 1];
            const float dt = p.t_s - q.t_s;
            const float d = std::hypot(p.x_m - q.x_m, p.y_m - q.y_m);
            if (!(dt >= 0.1f) || !(d / dt <= lim_.max_speed_m_s) ||
                !(std::fabs(wrapPi(p.theta_rad - q.theta_rad)) / dt <= lim_.max_rate_rad_s)) {
                return Status::InvalidArgument;
            }
            largo += d;
        }
        total_s_ = spec.waypoints[n - 1].t_s;
        if (!(total_s_ <= lim_.max_duration_s)) {
            return Status::InvalidArgument;
        }
        n_puntos_ = n;
        for (std::size_t i = 0; i < n; i++) {
            pts_[i] = spec.waypoints[i];
        }
        largo_m_ = largo;
        cargada_ = true;
        return Status::Ok;
    }

    vel_ = spec.speed_m_s;
    if (!enRango(vel_, 0.02f, lim_.max_speed_m_s)) {
        return Status::InvalidArgument;
    }
    switch (tipo_) {
    case RouteType::Line:
        if (!enRango(spec.length_m, 0.05f, lim_.max_length_m) || !std::isfinite(spec.heading_rad)) {
            return Status::InvalidArgument;
        }
        largo_m_ = spec.length_m;
        rumbo_ = wrapPi(spec.heading_rad);
        break;
    case RouteType::Circle:
    case RouteType::FigureEight:
        if (!enRango(spec.radius_m, lim_.min_radius_m, lim_.max_radius_m) || spec.laps < 1 ||
            spec.laps > lim_.max_laps) {
            return Status::InvalidArgument;
        }
        radio_ = spec.radius_m;
        horario_ = spec.clockwise;
        largo_m_ = static_cast<float>(spec.laps) * kDosPiF * radio_ * (tipo_ == RouteType::Circle ? 1.0f : 2.0f);
        break;
    default:
        return Status::InvalidArgument;
    }
    // Perfil trapezoidal (o triangular si no alcanza a llegar a la velocidad).
    const float s_acel = vel_ * vel_ / (2.0f * acel_);
    if (largo_m_ >= 2.0f * s_acel) {
        v_pico_ = vel_;
        t_acel_ = vel_ / acel_;
        t_crucero_ = (largo_m_ - 2.0f * s_acel) / vel_;
    } else {
        v_pico_ = std::sqrt(largo_m_ * acel_);
        t_acel_ = v_pico_ / acel_;
        t_crucero_ = 0.0f;
    }
    total_s_ = 2.0f * t_acel_ + t_crucero_;
    if (!(total_s_ <= lim_.max_duration_s)) {
        return Status::InvalidArgument;
    }
    cargada_ = true;
    return Status::Ok;
}

void RouteTrajectory::perfil(float t, float& s, float& v) const noexcept
{
    if (t <= t_acel_) {
        s = 0.5f * acel_ * t * t;
        v = acel_ * t;
    } else if (t <= t_acel_ + t_crucero_) {
        s = 0.5f * acel_ * t_acel_ * t_acel_ + v_pico_ * (t - t_acel_);
        v = v_pico_;
    } else {
        const float tau = std::fmax(0.0f, total_s_ - t);
        s = largo_m_ - 0.5f * acel_ * tau * tau;
        v = acel_ * tau;
    }
}

// Punto y tangente unitaria a la distancia s del inicio, en el marco de la pose inicial.
void RouteTrajectory::forma(float s, float& px, float& py, float& tx, float& ty) const noexcept
{
    if (tipo_ == RouteType::Line) {
        tx = std::cos(rumbo_);
        ty = std::sin(rumbo_);
        px = s * tx;
        py = s * ty;
        return;
    }
    const float vuelta = kDosPiF * radio_;
    bool horario = horario_;
    float sl = s;
    if (tipo_ == RouteType::FigureEight) {
        sl = std::fmod(s, 2.0f * vuelta);
        if (s >= largo_m_) {
            sl = 0.0f;  // final exacto: de vuelta en el origen
        }
        horario = sl >= vuelta;
        if (horario) {
            sl -= vuelta;
        }
    }
    const float phi = sl / radio_;
    const float sn = std::sin(phi);
    const float cs = std::cos(phi);
    const float lado = horario ? -1.0f : 1.0f;  // centro a la derecha o a la izquierda
    px = radio_ * sn;
    py = lado * radio_ * (1.0f - cs);
    tx = cs;
    ty = lado * sn;
}

void RouteTrajectory::puntos(float t, float& px, float& py, float& th, float& vx, float& vy,
                             float& w) const noexcept
{
    std::size_t k = 0;
    while (k + 2 < n_puntos_ && t >= pts_[k + 1].t_s) {
        k++;
    }
    const Waypoint& a = pts_[k];
    const Waypoint& b = pts_[k + 1];
    const float dt = b.t_s - a.t_s;
    const float lam = std::fmin(1.0f, std::fmax(0.0f, (t - a.t_s) / dt));
    const float dth = wrapPi(b.theta_rad - a.theta_rad);
    px = a.x_m + lam * (b.x_m - a.x_m);
    py = a.y_m + lam * (b.y_m - a.y_m);
    th = a.theta_rad + lam * dth;
    const bool fin = t >= total_s_;
    vx = fin ? 0.0f : (b.x_m - a.x_m) / dt;
    vy = fin ? 0.0f : (b.y_m - a.y_m) / dt;
    w = fin ? 0.0f : dth / dt;
}

Status RouteTrajectory::reference(float t_s, TrajectoryPoint& out) const noexcept
{
    if (!cargada_) {
        return Status::NotReady;
    }
    const float t = std::fmin(total_s_, std::fmax(0.0f, std::isfinite(t_s) ? t_s : 0.0f));
    float px, py, th_local, vx, vy, w;
    if (tipo_ == RouteType::Waypoints) {
        puntos(t, px, py, th_local, vx, vy, w);
    } else {
        float s, v, tx, ty;
        perfil(t, s, v);
        forma(s, px, py, tx, ty);
        th_local = 0.0f;
        vx = v * tx;
        vy = v * ty;
        w = 0.0f;
    }
    const float c = std::cos(inicio_.theta_rad);
    const float sn = std::sin(inicio_.theta_rad);
    out.t_s = t;
    out.pose.x_m = inicio_.x_m + c * px - sn * py;
    out.pose.y_m = inicio_.y_m + sn * px + c * py;
    out.pose.theta_rad = wrapPi(inicio_.theta_rad + th_local);
    out.twist_field.vx_m_s = c * vx - sn * vy;
    out.twist_field.vy_m_s = sn * vx + c * vy;
    out.twist_field.wz_rad_s = w;
    out.last = t >= total_s_;
    return Status::Ok;
}

Status RouteTrajectory::referenceAhead(float t_s, float anticipo_s, TrajectoryPoint& out) const noexcept
{
    const Status st = reference(t_s, out);
    if (st != Status::Ok || !(anticipo_s > 0.0f)) {
        return st;
    }
    TrajectoryPoint adelante;
    reference(t_s + anticipo_s, adelante);
    out.twist_field = adelante.twist_field;
    return Status::Ok;
}

}  // namespace striker
