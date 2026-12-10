# tm151: driver de la IMU TM151 de Striker v3.
#  - include/tm151_protocolo.h: tramas del protocolo EasyProfile en C, sin
#    ESP-IDF (se prueban en la PC contra la biblioteca del fabricante).
#  - include/tm151_imu.hpp: Tm151Imu, el adaptador C++ que implementa
#    striker::ISensorIMU con el puerto UART de striker_hal: escucha las
#    tramas crudas e integra el giroscopio con GyroHeading (striker_domain).
idf_component_register(
    SRCS "src/tm151_protocolo.c" "src/tm151_imu.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core striker_hal striker_domain
    PRIV_REQUIRES esp_timer esp_hw_support
)
