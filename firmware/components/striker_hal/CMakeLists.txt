# striker_hal: capa de acceso al hardware de Striker v3 (I2C, UART, MCPWM, GPIO,
# ADC/ULP y NVS). Es duena de cada bus y de su mutex.
# Ver docs/striker_v3/02_arquitectura_capas.md. Por ahora trae el canal MCPWM
# de los ESC (P4a); los demas perifericos llegan con sus paquetes.
idf_component_register(
    SRCS "src/esc_pwm.cpp"
    INCLUDE_DIRS "include"
    REQUIRES striker_core esp_driver_mcpwm
    PRIV_REQUIRES esp_driver_gpio
)
