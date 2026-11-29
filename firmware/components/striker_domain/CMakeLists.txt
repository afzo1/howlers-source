# striker_domain: calculo de Striker v3 en C++ sin ESP-IDF (cinematica de 3
# ruedas, PID, EKF, trayectorias y seguidor de ruta). Al no depender de ESP-IDF,
# tambien se compila y prueba en la PC (test/).
# Ver docs/striker_v3/02_arquitectura_capas.md. Hecho: angulo y velocidad de
# las ruedas a partir de los encoders (P4b), rumbo por integracion del
# giroscopio (P4c) y PID de rueda pid_ext (P5a).
idf_component_register(
    SRCS "src/encoder_velocity.cpp" "src/gyro_heading.cpp" "src/pid_ext.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core
)
