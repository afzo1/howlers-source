# tm151: driver canonico de la IMU TM151 de Striker v3 (capa 2).
#  - include/tm151_protocolo.h: tramas del protocolo EasyProfile en C, sin
#    ESP-IDF (se prueban en la PC contra la biblioteca del fabricante).
#  - include/tm151_imu.hpp: Tm151Imu, el adaptador C++ que implementa
#    striker::ISensorIMU con el puerto UART de striker_hal: escucha las
#    tramas crudas e integra el giroscopio con GyroHeading (striker_domain).
# Las carpetas v1_striker1 (biblioteca del fabricante) y standalone son las
# variantes viejas: las compilan las apps viejas con sus propias rutas y este
# componente no las usa (docs/striker_v3/02_arquitectura_capas.md, 2.3).
idf_component_register(
    SRCS "src/tm151_protocolo.c" "src/tm151_imu.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core striker_hal striker_domain
    PRIV_REQUIRES esp_timer esp_hw_support
)
