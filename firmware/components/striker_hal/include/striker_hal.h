/*
 * striker_hal: capa de acceso al hardware de Striker v3.
 *
 * Perifericos del ESP32-S3 que usan los drivers: el canal MCPWM de un ESC
 * (striker_hal/esc_pwm.hpp), los encoders leidos por el ULP-RISC-V con su
 * vigilante (striker_hal/ulp_encoders.h) y el puerto UART de un sensor
 * (striker_hal/uart_port.hpp).
 */
#pragma once
