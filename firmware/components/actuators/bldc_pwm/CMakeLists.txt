# bldc_pwm: driver canonico de los ESC de Striker v3 (capa 2).
#  - include/bldc_pwm.h: modelo de pulsos en C, sin ESP-IDF (se prueba en la PC).
#  - include/esc_motors.hpp: EscMotors, el adaptador C++ que implementa
#    striker::IMotors con el canal MCPWM de striker_hal.
# Las carpetas v1_striker1, v2_striker2 y autotuning son las variantes viejas:
# las compilan las apps viejas con sus propias rutas y este componente no las usa
# (docs/striker_v3/02_arquitectura_capas.md, 2.3).
idf_component_register(
    SRCS "src/esc_motors.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core striker_hal
)
