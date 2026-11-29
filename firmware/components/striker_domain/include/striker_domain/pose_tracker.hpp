// Seguidor de ruta (P6b, plan 6.5): la velocidad de la referencia más una
// corrección proporcional al error de pose, pasada al marco del cuerpo.
//
//   v_campo = v_ref + k_pos·(p_ref − p)      (corrección recortada a max_corr_m_s)
//   ω       = ω_ref + k_theta·(θ_ref − θ)    (corrección recortada a max_corr_rad_s)
//
// y al final se recorta la velocidad lineal a max_speed_m_s (sin cambiar su
// dirección) y la de giro a max_rate_rad_s. Guarda el último error en el marco
// del campo (ex, ey, eθ: las gráficas de la demostración).
#pragma once

#include "striker/motion.hpp"

namespace striker {

class PoseTracker final : public IPathTracker {
public:
    struct Config {
        float k_pos{1.5f};           ///< 1/s
        float k_theta{2.0f};         ///< 1/s
        float max_corr_m_s{0.15f};
        float max_corr_rad_s{1.0f};
        float max_speed_m_s{0.5f};
        float max_rate_rad_s{2.0f};
    };

    PoseTracker() noexcept : PoseTracker(Config{}) {}
    explicit PoseTracker(const Config& c) noexcept : cfg_(c) {}
    void configure(const Config& c) noexcept { cfg_ = c; }
    const Config& config() const noexcept { return cfg_; }

    void reset() noexcept override;
    BodyTwist command(const TrajectoryPoint& reference, const Pose2D& estimate) noexcept override;

    float ex() const noexcept { return ex_; }
    float ey() const noexcept { return ey_; }
    float eth() const noexcept { return eth_; }

private:
    Config cfg_{};
    float ex_{}, ey_{}, eth_{};
};

}  // namespace striker
