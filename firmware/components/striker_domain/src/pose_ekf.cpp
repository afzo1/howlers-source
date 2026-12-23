#include "striker_domain/pose_ekf.hpp"

#include <cmath>

#include "striker_domain/angle.hpp"

namespace striker {

namespace {
constexpr int kN = 6;
constexpr int kX = 0, kY = 1, kTh = 2, kVx = 3, kVy = 4, kW = 5;

inline float cuad(float v) noexcept { return v * v; }
}  // namespace

PoseEkf::PoseEkf() noexcept : PoseEkf(Config{}) {}

PoseEkf::PoseEkf(const Config& c) noexcept : cfg_(c)
{
    reset(Pose2D{});
}

void PoseEkf::configure(const Config& c) noexcept
{
    cfg_ = c;
}

void PoseEkf::initCov() noexcept
{
    for (auto& fila : p_) {
        for (float& v : fila) {
            v = 0.0f;
        }
    }
    p_[kX][kX] = p_[kY][kY] = cuad(cfg_.init_pos_std_m);
    p_[kTh][kTh] = cuad(cfg_.init_yaw_std_rad);
    p_[kVx][kVx] = p_[kVy][kVy] = p_[kW][kW] = cuad(cfg_.init_vel_std);
}

void PoseEkf::reset(const Pose2D& initial) noexcept
{
    x_[kX] = initial.x_m;
    x_[kY] = initial.y_m;
    x_[kTh] = wrapPi(initial.theta_rad);
    x_[kVx] = x_[kVy] = x_[kW] = 0.0f;
    initCov();
    anclado_ = false;
    yaw0_ = 0.0f;
    rechazos_seguidos_ = 0;
    yaw_rechazos_ = 0;
    reanclajes_ = 0;
}

void PoseEkf::predict(float dt) noexcept
{
    const float c = std::cos(x_[kTh]);
    const float s = std::sin(x_[kTh]);
    const float vx = x_[kVx];
    const float vy = x_[kVy];
    x_[kX] += (vx * c - vy * s) * dt;
    x_[kY] += (vx * s + vy * c) * dt;
    x_[kTh] = wrapPi(x_[kTh] + x_[kW] * dt);

    float f[kN][kN] = {};
    for (int i = 0; i < kN; i++) {
        f[i][i] = 1.0f;
    }
    f[kX][kTh] = (-vx * s - vy * c) * dt;
    f[kX][kVx] = c * dt;
    f[kX][kVy] = -s * dt;
    f[kY][kTh] = (vx * c - vy * s) * dt;
    f[kY][kVx] = s * dt;
    f[kY][kVy] = c * dt;
    f[kTh][kW] = dt;

    float fp[kN][kN];
    for (int i = 0; i < kN; i++) {
        for (int k = 0; k < kN; k++) {
            float a = 0.0f;
            for (int m = 0; m < kN; m++) {
                a += f[i][m] * p_[m][k];
            }
            fp[i][k] = a;
        }
    }
    for (int i = 0; i < kN; i++) {
        for (int k = i; k < kN; k++) {
            float a = 0.0f;
            for (int m = 0; m < kN; m++) {
                a += fp[i][m] * f[k][m];
            }
            p_[i][k] = a;
            p_[k][i] = a;
        }
    }
    const float qa = cfg_.accel_std_m_s2 * dt;
    const float qal = cfg_.alpha_std_rad_s2 * dt;
    p_[kX][kX] += cuad(0.5f * qa * dt);
    p_[kY][kY] += cuad(0.5f * qa * dt);
    p_[kTh][kTh] += cuad(0.5f * qal * dt);
    p_[kVx][kVx] += cuad(qa);
    p_[kVy][kVy] += cuad(qa);
    p_[kW][kW] += cuad(qal);
}

// Medida escalar del estado j con innovación innov y varianza var.
void PoseEkf::update(int j, float innov, float var) noexcept
{
    const float s = p_[j][j] + var;
    if (!(s > 0.0f) || !std::isfinite(innov)) {
        return;
    }
    float k[kN];
    for (int i = 0; i < kN; i++) {
        k[i] = p_[i][j] / s;
        x_[i] += k[i] * innov;
    }
    // Joseph: P = (I − K·e_jᵀ)·P·(I − K·e_jᵀ)ᵀ + var·K·Kᵀ
    float ap[kN][kN];
    for (int i = 0; i < kN; i++) {
        for (int m = 0; m < kN; m++) {
            ap[i][m] = p_[i][m] - k[i] * p_[j][m];
        }
    }
    for (int i = 0; i < kN; i++) {
        for (int m = i; m < kN; m++) {
            const float v = ap[i][m] - ap[i][j] * k[m] + var * k[i] * k[m];
            p_[i][m] = v;
            p_[m][i] = v;
        }
    }
    x_[kTh] = wrapPi(x_[kTh]);
}

bool PoseEkf::valid() const noexcept
{
    for (int i = 0; i < kN; i++) {
        if (!std::isfinite(x_[i]) || !(p_[i][i] > 0.0f) || !(p_[i][i] < 1.0e6f)) {
            return false;
        }
    }
    return true;
}

void PoseEkf::output(EstimatorOutput& out, bool healthy) const noexcept
{
    out.pose.x_m = x_[kX];
    out.pose.y_m = x_[kY];
    out.pose.theta_rad = x_[kTh];
    out.twist_body.vx_m_s = x_[kVx];
    out.twist_body.vy_m_s = x_[kVy];
    out.twist_body.wz_rad_s = x_[kW];
    out.position_std_m = std::sqrt(std::fmax(0.0f, p_[kX][kX] + p_[kY][kY]));
    out.heading_std_rad = std::sqrt(std::fmax(0.0f, p_[kTh][kTh]));
    out.healthy = healthy;
}

Status PoseEkf::step(const EstimatorInput& in, EstimatorOutput& out) noexcept
{
    if (!(in.dt_s > 0.0f && in.dt_s <= 0.2f)) {
        output(out, valid());
        return Status::InvalidArgument;
    }
    predict(in.dt_s);

    if (in.odometry_valid) {
        const float vv = cuad(cfg_.odo_v_std_m_s);
        update(kVx, in.odometry.vx_m_s - x_[kVx], vv);
        update(kVy, in.odometry.vy_m_s - x_[kVy], vv);
        update(kW, in.odometry.wz_rad_s - x_[kW], cuad(cfg_.odo_w_std_rad_s));
    }
    if (in.imu_valid) {
        update(kW, in.imu.yaw_rate_rad_s - x_[kW], cuad(cfg_.gyro_std_rad_s));
        if (!anclado_) {
            yaw0_ = wrapPi(in.imu.yaw_rad - x_[kTh]);
            anclado_ = true;
            rechazos_seguidos_ = 0;
        } else {
            const float innov = wrapPi(in.imu.yaw_rad - yaw0_ - x_[kTh]);
            const float var = cuad(cfg_.yaw_std_rad);
            const float puerta = std::fmax(cfg_.yaw_gate_rad, 5.0f * std::sqrt(p_[kTh][kTh] + var));
            if (std::fabs(innov) > puerta) {
                yaw_rechazos_++;
                if (++rechazos_seguidos_ >= cfg_.yaw_reanchor) {
                    yaw0_ = wrapPi(in.imu.yaw_rad - x_[kTh]);  // la IMU se reinició: nueva referencia
                    reanclajes_++;
                    rechazos_seguidos_ = 0;
                }
            } else {
                rechazos_seguidos_ = 0;
                update(kTh, innov, var);
            }
        }
    }

    if (!valid()) {
        // Se reinicia la covarianza; el estado, si es finito, se conserva.
        for (float& v : x_) {
            if (!std::isfinite(v)) {
                v = 0.0f;
            }
        }
        initCov();
        output(out, false);
        return Status::Fault;
    }
    output(out, true);
    return Status::Ok;
}

}  // namespace striker
