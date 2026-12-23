// Striker v3 - PID de rueda pid_ext. Ver pid_ext.hpp.
#include "striker_domain/pid_ext.hpp"

#include <cmath>

namespace striker {

STRIKER_LAZO_PID void PidExt::recompute() noexcept
{
    // Las mismas operaciones, en el mismo orden, que pid_calc_discrete del banco:
    // así los cocientes salen con los mismos bits.
    const float kp = g_.kp;
    const float ki = g_.ki;
    const float kd = g_.kd;
    const float beta = kBeta;
    const float ts = ts_;
    const float b0 = (kp * (1 + beta * ts)) + (ki * ts * (1 + beta * ts)) + (kd * beta);
    const float b1 = (-kp * (2 + beta * ts)) + (ki * ts) + (kd * (2 * beta));
    const float b2 = kp + (kd * beta);
    const float a0 = 1 + beta * ts;
    const float a1 = -(2 + beta * ts);
    const float a2 = 1;
    c0_ = b0 / a0;
    c1_ = b1 / a0;
    c2_ = b2 / a0;
    d1_ = a1 / a0;
    d2_ = a2 / a0;
}

STRIKER_LAZO_PID Status PidExt::configure(float period_s, float out_min, float out_max) noexcept
{
    if (!(period_s > 0.0f) || !std::isfinite(period_s) || !std::isfinite(out_min) || !std::isfinite(out_max) ||
        !(out_min < out_max)) {
        return Status::InvalidArgument;
    }
    ts_ = period_s * 1000.0f;  // en ms, como SAMPLE_TIME del banco
    out_min_ = out_min;
    out_max_ = out_max;
    recompute();
    return Status::Ok;
}

STRIKER_LAZO_PID Status PidExt::setGains(const PidGains& gains) noexcept
{
    if (!std::isfinite(gains.kp) || !std::isfinite(gains.ki) || !std::isfinite(gains.kd) || gains.kp < 0.0f ||
        gains.ki < 0.0f || gains.kd < 0.0f) {
        return Status::InvalidArgument;
    }
    g_ = gains;
    recompute();
    return Status::Ok;
}

STRIKER_LAZO_PID void PidExt::reset() noexcept
{
    e1_ = 0.0f;
    e2_ = 0.0f;
    u1_ = 0.0f;
    u2_ = 0.0f;
}

STRIKER_LAZO_PID float PidExt::update(float setpoint, float measurement) noexcept
{
    const float e = setpoint - measurement;
    float out = c0_ * e + c1_ * e1_ + c2_ * e2_ - d1_ * u1_ - d2_ * u2_;
    out = (out < out_max_) ? out : out_max_;  // MIN(output, max_output)
    out = (out > out_min_) ? out : out_min_;  // MAX(output, min_output)
    e2_ = e1_;
    e1_ = e;
    u2_ = u1_;
    u1_ = out;
    return out;
}

}  // namespace striker
