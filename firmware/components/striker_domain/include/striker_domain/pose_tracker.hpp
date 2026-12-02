// Seguidor de ruta (P6b, plan 6.5): la velocidad de la referencia más una
// corrección proporcional al error de pose, pasada al marco del cuerpo.
//
//   v_campo = v_ref + k_pos·(p_ref − p)      (corrección recortada a max_corr_m_s)
//   ω       = ω_ref + k_theta·eθ + ki_theta·∫eθ dt   (corrección recortada a max_corr_rad_s)
//
// La parte integral del rumbo (P6b, guía 12) quita el error que deja una rueda
// que empuja menos que las otras (patina o llega a su límite): con solo la
// parte proporcional, un giro parásito de 0,5 rad/s deja 0,5/k_theta rad de
// error. En la simulación de la prueba, con B empujando un 20 % menos, el error de
// rumbo de un círculo baja de 3,6° a 1,0° RMS. La integral se recorta a
// ±max_int_rad_s y el tiempo sale de t_s de la referencia.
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
        float ki_theta{4.0f};        ///< 1/s²
        float max_int_rad_s{0.8f};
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
    float headingIntegral() const noexcept { return int_th_; }

private:
    Config cfg_{};
    float ex_{}, ey_{}, eth_{};
    float int_th_{};     ///< parte integral del rumbo (rad/s)
    float t_prev_{};
    bool hay_prev_{false};
};

/// (E2, P7) Prealimentación del giro por patinaje (SlipYawModel, guía 13): si el
/// robot gira solo yaw_per_m_x·vx + yaw_per_m_y·vy rad/s al trasladarse, la
/// orden lleva ese giro restado y el giro real queda en el pedido. Lo que el
/// modelo no explica lo corrige la parte integral del rumbo de PoseTracker.
/// Con los dos coeficientes en cero devuelve la orden igual.
inline BodyTwist compensateSlipYaw(const BodyTwist& cmd, float yaw_per_m_x, float yaw_per_m_y) noexcept
{
    BodyTwist out = cmd;
    out.wz_rad_s -= yaw_per_m_x * cmd.vx_m_s + yaw_per_m_y * cmd.vy_m_s;
    return out;
}

}  // namespace striker
