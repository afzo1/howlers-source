idf_component_register(
    SRCS "main.c" "tareas.c" "medicion.c" "consola.c"
         "primitivas.cpp" "modos.cpp" "supervisor.c" "red.c" "protocolo.c"
         "robot.cpp" "motores.cpp" "prueba_motor.c" "escalon.c" "encoders.cpp" "imu.cpp"
         "autotune.c" "almacen.cpp" "nav.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES striker_core striker_hal striker_domain bldc_pwm tm151 autotune_client
                  console esp_driver_gptimer esp_driver_mcpwm esp_driver_gpio esp_driver_uart
                  esp_timer heap esp_psram esp_wifi esp_netif esp_event nvs_flash lwip
)
