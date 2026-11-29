#include "striker_domain/omni_kinematics.hpp"

#include <cmath>

namespace striker {

Status OmniKinematics::configure(const WheelGeometry& g) noexcept
{
    ok_ = false;
    const float r = g.wheel_radius_m;
    const float l = g.base_radius_m;
    if (!(r > 0.005f && r < 0.2f) || !(l > 0.02f && l < 0.5f)) {
        return Status::InvalidArgument;
    }
    float gm[3][3];  // geometría sin r ni signos
    float k[3];
    for (int i = 0; i < 3; i++) {
        const auto iu = static_cast<std::size_t>(i);
        const std::int8_t s = g.motor_sign[iu];
        const float al = g.wheel_angle_rad[iu];
        if ((s != 1 && s != -1) || !std::isfinite(al)) {
            return Status::InvalidArgument;
        }
        gm[i][0] = -std::sin(al);
        gm[i][1] = std::cos(al);
        gm[i][2] = l;
        k[i] = static_cast<float>(s) / r;
    }
    // Inversa por la adjunta. Con tres ruedas a 120°, |det| = 2,6·L.
    const float c00 = gm[1][1] * gm[2][2] - gm[1][2] * gm[2][1];
    const float c01 = gm[1][2] * gm[2][0] - gm[1][0] * gm[2][2];
    const float c02 = gm[1][0] * gm[2][1] - gm[1][1] * gm[2][0];
    const float det = gm[0][0] * c00 + gm[0][1] * c01 + gm[0][2] * c02;
    if (!(std::fabs(det) > 0.5f * l)) {
        return Status::InvalidArgument;
    }
    float gi[3][3];
    gi[0][0] = c00;
    gi[1][0] = c01;
    gi[2][0] = c02;
    gi[0][1] = gm[0][2] * gm[2][1] - gm[0][1] * gm[2][2];
    gi[1][1] = gm[0][0] * gm[2][2] - gm[0][2] * gm[2][0];
    gi[2][1] = gm[0][1] * gm[2][0] - gm[0][0] * gm[2][1];
    gi[0][2] = gm[0][1] * gm[1][2] - gm[0][2] * gm[1][1];
    gi[1][2] = gm[0][2] * gm[1][0] - gm[0][0] * gm[1][2];
    gi[2][2] = gm[0][0] * gm[1][1] - gm[0][1] * gm[1][0];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            a_[i][j] = k[i] * gm[i][j];
            inv_[i][j] = gi[i][j] / det / k[j];  // A⁻¹ = G⁻¹ · diag(1/k)
        }
    }
    ok_ = true;
    return Status::Ok;
}

void OmniKinematics::aplicar(const float m[3][3], const float in[3], float out[3]) const noexcept
{
    for (int i = 0; i < 3; i++) {
        out[i] = ok_ ? (m[i][0] * in[0] + m[i][1] * in[1] + m[i][2] * in[2]) : 0.0f;
    }
}

void OmniKinematics::toWheels(const BodyTwist& body, WheelSpeeds& wheels) const noexcept
{
    const float in[3] = {body.vx_m_s, body.vy_m_s, body.wz_rad_s};
    float out[3];
    aplicar(a_, in, out);
    for (std::size_t i = 0; i < 3; i++) {
        wheels.rad_s[i] = out[i];
    }
}

void OmniKinematics::toBody(const WheelSpeeds& wheels, BodyTwist& body) const noexcept
{
    const float in[3] = {wheels.rad_s[0], wheels.rad_s[1], wheels.rad_s[2]};
    float out[3];
    aplicar(inv_, in, out);
    body.vx_m_s = out[0];
    body.vy_m_s = out[1];
    body.wz_rad_s = out[2];
}

void OmniKinematics::toBodyDelta(const PerWheel<float>& giro_rad, float& dx_m, float& dy_m,
                                 float& dth_rad) const noexcept
{
    const float in[3] = {giro_rad[0], giro_rad[1], giro_rad[2]};
    float out[3];
    aplicar(inv_, in, out);
    dx_m = out[0];
    dy_m = out[1];
    dth_rad = out[2];
}

float OmniKinematics::limitWheels(WheelSpeeds& w, float max_rad_s) noexcept
{
    float m = 0.0f;
    for (float v : w.rad_s) {
        m = std::fmax(m, std::fabs(v));
    }
    if (!(max_rad_s > 0.0f)) {
        w.rad_s = {};
        return 0.0f;
    }
    if (m <= max_rad_s) {
        return 1.0f;
    }
    const float f = max_rad_s / m;
    for (float& v : w.rad_s) {
        v *= f;
    }
    return f;
}

}  // namespace striker
