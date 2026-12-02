#include "striker_domain/pose_tracker.hpp"

#include <cmath>

#include "striker_domain/angle.hpp"

namespace striker {

void PoseTracker::reset() noexcept
{
    ex_ = ey_ = eth_ = 0.0f;
    int_th_ = 0.0f;
    t_prev_ = 0.0f;
    hay_prev_ = false;
}

BodyTwist PoseTracker::command(const TrajectoryPoint& ref, const Pose2D& est) noexcept
{
    ex_ = ref.pose.x_m - est.x_m;
    ey_ = ref.pose.y_m - est.y_m;
    eth_ = wrapPi(ref.pose.theta_rad - est.theta_rad);

    float cx = cfg_.k_pos * ex_;
    float cy = cfg_.k_pos * ey_;
    const float c = std::hypot(cx, cy);
    if (c > cfg_.max_corr_m_s) {
        cx *= cfg_.max_corr_m_s / c;
        cy *= cfg_.max_corr_m_s / c;
    }
    // Integral del rumbo con el tiempo de la referencia (0 en el primer llamado).
    float dt = 0.0f;
    if (hay_prev_ && ref.t_s > t_prev_) {
        dt = std::fmin(ref.t_s - t_prev_, 0.05f);
    }
    t_prev_ = ref.t_s;
    hay_prev_ = true;
    if (std::isfinite(eth_)) {
        int_th_ += cfg_.ki_theta * eth_ * dt;
        int_th_ = std::fmax(-cfg_.max_int_rad_s, std::fmin(cfg_.max_int_rad_s, int_th_));
    }
    const float cw =
        std::fmax(-cfg_.max_corr_rad_s, std::fmin(cfg_.max_corr_rad_s, cfg_.k_theta * eth_ + int_th_));

    float vfx = ref.twist_field.vx_m_s + cx;
    float vfy = ref.twist_field.vy_m_s + cy;
    float w = ref.twist_field.wz_rad_s + cw;
    if (!std::isfinite(vfx) || !std::isfinite(vfy) || !std::isfinite(w)) {
        return BodyTwist{};
    }
    const float v = std::hypot(vfx, vfy);
    if (v > cfg_.max_speed_m_s) {
        vfx *= cfg_.max_speed_m_s / v;
        vfy *= cfg_.max_speed_m_s / v;
    }
    w = std::fmax(-cfg_.max_rate_rad_s, std::fmin(cfg_.max_rate_rad_s, w));

    // Campo → cuerpo: girar por −θ.
    const float cs = std::cos(est.theta_rad);
    const float sn = std::sin(est.theta_rad);
    BodyTwist out;
    out.vx_m_s = cs * vfx + sn * vfy;
    out.vy_m_s = -sn * vfx + cs * vfy;
    out.wz_rad_s = w;
    return out;
}

}  // namespace striker
