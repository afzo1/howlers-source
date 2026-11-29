// Rutas de la demostración (P6b, plan 6.5 y 6.6): la referencia de pose y de
// velocidad en función del tiempo para una recta, un círculo, un ocho o una
// lista de puntos.
//
// - Las formas se definen en el marco de la pose inicial (origen en el robot y x
//   hacia su frente) y se llevan al marco del campo con esa pose.
// - Recta, círculo y ocho: el robot mantiene el rumbo inicial (es omnidireccional)
//   y recorre la forma con un perfil de velocidad trapezoidal: acelera con
//   max_accel hasta speed_m_s, sigue y frena igual hasta parar al final.
//   · Recta: length_m en la dirección heading_rad (0 = al frente, π/2 = a la izquierda).
//   · Círculo: radio radius_m que empieza hacia el frente, antihorario (centro a
//     la izquierda) u horario (centro a la derecha); laps vueltas.
//   · Ocho: un círculo antihorario y luego uno horario del mismo radio, que se
//     tocan en el origen; laps veces.
// - Puntos: (x, y, θ, t) con t creciente desde 0 en el origen; entre dos puntos,
//   la pose se interpola en línea recta y la velocidad es la del tramo.
#pragma once

#include <cstdint>

#include "striker/motion.hpp"

namespace striker {

class RouteTrajectory final : public ITrajectory {
public:
    struct Limits {
        float max_speed_m_s{0.5f};
        float max_accel_m_s2{0.5f};
        float max_rate_rad_s{2.0f};   ///< giro de una ruta por puntos
        float max_length_m{3.0f};     ///< recta, y distancia de un punto al origen
        float min_radius_m{0.15f};
        float max_radius_m{1.2f};
        std::uint8_t max_laps{3};
        float max_duration_s{90.0f};
    };

    RouteTrajectory() noexcept : RouteTrajectory(Limits{}) {}
    explicit RouteTrajectory(const Limits& l) noexcept : lim_(l) {}
    void setLimits(const Limits& l) noexcept { lim_ = l; }
    const Limits& limits() const noexcept { return lim_; }

    /// InvalidArgument (y la ruta anterior queda descargada) si algún campo está
    /// fuera de los límites o no es un número.
    Status load(const RouteSpec& spec, const Pose2D& start) noexcept override;
    /// NotReady sin ruta cargada. t se recorta a [0, duración]; last en el final.
    Status reference(float t_s, TrajectoryPoint& out) const noexcept override;
    /// Como reference(), pero con la velocidad de prealimentación de t + anticipo_s:
    /// compensa lo que tardan las ruedas en seguir su consigna (retardo del ESC y
    /// del PID). En la simulación de la prueba, 0,15 s reduce el error a la mitad.
    Status referenceAhead(float t_s, float anticipo_s, TrajectoryPoint& out) const noexcept;
    float duration_s() const noexcept override { return cargada_ ? total_s_ : 0.0f; }
    bool loaded() const noexcept { return cargada_; }
    float length_m() const noexcept { return cargada_ ? largo_m_ : 0.0f; }
    RouteType type() const noexcept { return tipo_; }

private:
    void perfil(float t, float& s, float& v) const noexcept;
    void forma(float s, float& px, float& py, float& tx, float& ty) const noexcept;
    void puntos(float t, float& px, float& py, float& th, float& vx, float& vy, float& w) const noexcept;

    Limits lim_{};
    bool cargada_{false};
    RouteType tipo_{RouteType::Line};
    Pose2D inicio_{};
    float vel_{}, acel_{}, largo_m_{}, rumbo_{}, radio_{};
    bool horario_{};
    float v_pico_{}, t_acel_{}, t_crucero_{}, total_s_{};
    std::uint8_t n_puntos_{};
    std::array<Waypoint, kMaxWaypoints> pts_{};
};

}  // namespace striker
