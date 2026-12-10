# bldc_pwm: driver de los ESC de Striker v3.
#  - include/bldc_pwm.h: modelo de pulsos en C, sin ESP-IDF (se prueba en la PC).
#  - include/esc_motors.hpp: EscMotors, el adaptador C++ que implementa
#    striker::IMotors con el canal MCPWM de striker_hal.
idf_component_register(
    SRCS "src/esc_motors.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core striker_hal
)
