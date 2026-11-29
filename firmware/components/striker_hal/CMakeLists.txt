# striker_hal: capa de acceso al hardware de Striker v3 (I2C, UART, MCPWM, GPIO,
# ADC/ULP y NVS). Es duena de cada bus y de su mutex.
# Ver docs/striker_v3/02_arquitectura_capas.md. Trae el canal MCPWM de los ESC
# (P4a), los encoders leidos por el ULP-RISC-V con su vigilante (P4b) y el
# puerto UART de la IMU TM151 (P4c); los demas perifericos llegan con sus
# paquetes.
idf_component_register(
    SRCS "src/esc_pwm.cpp" "src/ulp_encoders.c" "src/uart_port.cpp"
    INCLUDE_DIRS "include"
    # ulp, soc y esp_adc van en REQUIRES (no en PRIV_REQUIRES): ESP-IDF compila
    # el programa del ULP solo con las rutas publicas de este componente.
    REQUIRES striker_core esp_driver_mcpwm ulp soc esp_adc
    PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_timer esp_hw_support
)

# Programa del ULP-RISC-V (ulp/ulp_main.c). ESP-IDF lo compila aparte, lo
# incrusta en el binario y genera ulp_main.h con sus variables (prefijo ulp_),
# que solo usa src/ulp_encoders.c. Binario: build/esp-idf/striker_hal/ulp_main/ulp_main.bin
set(ulp_app_name ulp_main)
set(ulp_riscv_sources "ulp/ulp_main.c")
set(ulp_exp_dep_srcs "src/ulp_encoders.c")
ulp_embed_binary(${ulp_app_name} "${ulp_riscv_sources}" "${ulp_exp_dep_srcs}")
