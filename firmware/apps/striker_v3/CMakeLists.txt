# Striker v3: firmware unificado para Striker 1 y Striker 2 (ESP32-S3).
# Usa los componentes de firmware/components: striker_core (contrato),
# striker_hal (perifericos y ULP), bldc_pwm (ESC), tm151 (IMU de Striker 1),
# striker_domain (calculo sin ESP-IDF) y autotune_client (servidor de autotuning).
cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(striker_v3)
