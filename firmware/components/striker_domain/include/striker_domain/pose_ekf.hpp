// Estimador de la pose del robot (P6b): filtro de Kalman extendido (EKF) de 6
// estados en float, en el marco del campo (x, y y θ antihorario, como el rumbo
// de la TM151).
//
// Estados: x, y, θ y la velocidad del cuerpo en su propio marco (vx, vy, ω).
// - Predicción: velocidad constante; la posición avanza con la velocidad del
//   cuerpo girada por θ (lo no lineal del modelo).
// - Correcciones, una por una (medidas escalares, sin invertir matrices): vx, vy
//   y ω de la odometría de las ruedas; ω del giroscopio, y θ del rumbo de la IMU
//   (GyroHeading), referido al rumbo que tenía la IMU al empezar.
// - Un rumbo que no cuadra (más de max(yaw_gate_rad, 5 σ)) se descarta: así se
//   ve un reinicio de la TM151. Tras yaw_reanchor rechazos seguidos, el rumbo de
//   la IMU se toma de nuevo como referencia y se sigue.
// - Sin IMU, solo odometría: el error de rumbo crece con lo que patinen las ruedas.
// La covarianza se actualiza en la forma de Joseph y se mantiene simétrica.
#pragma once

#include <cstdint>

#include "striker/estimation.hpp"

namespace striker {

class PoseEkf final : public IStateEstimator {
public:
    struct Config {
        float accel_std_m_s2{2.0f};      ///< ruido de proceso: cambio de la velocidad lineal
        float alpha_std_rad_s2{8.0f};    ///< ruido de proceso: cambio de la velocidad de giro
        float odo_v_std_m_s{0.03f};      ///< odometría: vx y vy
        float odo_w_std_rad_s{0.3f};     ///< odometría: ω (al girar, las ruedas patinan)
        float gyro_std_rad_s{0.02f};     ///< velocidad de giro de la IMU
        float yaw_std_rad{0.01f};        ///< rumbo de la IMU
        float yaw_gate_rad{0.35f};       ///< diferencia mínima para descartar un rumbo
        std::uint8_t yaw_reanchor{10};   ///< rechazos seguidos antes de volver a referir el rumbo
        float init_pos_std_m{0.01f};
        float init_yaw_std_rad{0.01f};
        float init_vel_std{0.05f};       ///< m/s y rad/s
    };

    PoseEkf() noexcept;
    explicit PoseEkf(const Config& c) noexcept;
    void configure(const Config& c) noexcept;

    void reset(const Pose2D& initial) noexcept override;
    /// InvalidArgument (sin cambiar el estado) si dt no está en (0, 0,2] s;
    /// Fault si la covarianza dejó de ser válida (se reinicia y sigue).
    Status step(const EstimatorInput& in, EstimatorOutput& out) noexcept override;
    const char* name() const noexcept override { return "EKF de 6 estados"; }

    std::uint32_t yawRejected() const noexcept { return yaw_rechazos_; }
    std::uint32_t reanchors() const noexcept { return reanclajes_; }
    const Config& config() const noexcept { return cfg_; }

private:
    void predict(float dt) noexcept;
    void update(int j, float innov, float var) noexcept;
    bool valid() const noexcept;
    void initCov() noexcept;
    void output(EstimatorOutput& out, bool healthy) const noexcept;

    Config cfg_{};
    float x_[6]{};     ///< x, y, θ, vx, vy, ω
    float p_[6][6]{};
    bool anclado_{false};
    float yaw0_{};     ///< rumbo de la IMU menos θ al anclar
    std::uint8_t rechazos_seguidos_{};
    std::uint32_t yaw_rechazos_{};
    std::uint32_t reanclajes_{};
};

}  // namespace striker
