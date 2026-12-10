# striker_domain: calculo de Striker v3 en C++ sin ESP-IDF (cinematica de 3
# ruedas, PID, EKF, trayectorias y seguidor de ruta). Al no depender de ESP-IDF,
# tambien se compila y prueba en la PC (test/).
# Contiene: angulo y velocidad de las ruedas a partir de los encoders, rumbo por
# integracion del giroscopio, PID de rueda pid_ext, trayectoria de excitacion del
# autotuning, detector de atasco de una rueda, cinematica, EKF, rutas y seguidor.
idf_component_register(
    SRCS "src/encoder_velocity.cpp" "src/gyro_heading.cpp" "src/pid_ext.cpp" "src/excitation_trajectory.cpp"
         "src/stall_detector.cpp" "src/omni_kinematics.cpp" "src/pose_ekf.cpp" "src/route_trajectory.cpp"
         "src/pose_tracker.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core
)
