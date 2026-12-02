// Cinemática de un robot de 3 ruedas omnidireccionales (P6b).
//
// Marco del cuerpo: x hacia el frente, y hacia la izquierda y z hacia arriba;
// el giro antihorario visto desde arriba es positivo, como el rumbo de la TM151.
// La rueda i está en el ángulo α_i (medido desde x, en sentido antihorario), a
// la distancia L del centro, y empuja en la tangente de ese círculo:
//
//     ω_i = s_i / r · (−sen α_i · vx + cos α_i · vy + L · wz)
//
// con ω_i la velocidad de la rueda en rad/s (la que sigue su PID: la del eje de
// la rueda) y s_i = drive_sign[i]: +1 si la rueda, con velocidad +, empuja el
// robot en sentido antihorario. El signo de cada ESC (motor_sign) y la reducción
// y el signo de cada encoder (gear_ratio, encoder_sign) los aplican EscMotors y
// EncoderVelocity antes del PID.
//
// La cinemática del banco (cal_lin_to_ang_velocity de mov_calculation.c) es este
// modelo con R en −60°, L en +60° y B en 180°, signos +1, r = 3,25 cm y 3,2
// vueltas de encoder por vuelta de rueda (N / 5); la prueba en la PC lo compara.
#pragma once

#include "striker/motion.hpp"
#include "striker/robot_config.hpp"

namespace striker {

class OmniKinematics final : public IKinematics {
public:
    OmniKinematics() noexcept = default;

    /// Calcula las matrices. InvalidArgument si r o L están fuera de rango, un
    /// signo no es ±1 o las ruedas no permiten mover el robot en todas direcciones.
    Status configure(const WheelGeometry& g) noexcept;
    bool configured() const noexcept { return ok_; }

    /// Velocidad del cuerpo → velocidad de cada rueda (ceros si no está configurada).
    void toWheels(const BodyTwist& body, WheelSpeeds& wheels) const noexcept override;
    /// Velocidad de cada rueda → velocidad del cuerpo.
    void toBody(const WheelSpeeds& wheels, BodyTwist& body) const noexcept override;
    /// Giro de cada rueda (rad) → desplazamiento del cuerpo en su propio marco.
    void toBodyDelta(const PerWheel<float>& giro_rad, float& dx_m, float& dy_m,
                     float& dth_rad) const noexcept;

    /// Si alguna rueda pasa de max_rad_s, escala las tres por igual (mantiene
    /// la dirección del movimiento). Devuelve el factor aplicado (≤ 1).
    static float limitWheels(WheelSpeeds& w, float max_rad_s) noexcept;

private:
    void aplicar(const float m[3][3], const float in[3], float out[3]) const noexcept;

    float a_[3][3]{};    ///< cuerpo → ruedas
    float inv_[3][3]{};  ///< ruedas → cuerpo
    bool ok_{false};
};

}  // namespace striker
