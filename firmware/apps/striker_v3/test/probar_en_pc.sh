#!/usr/bin/env bash
# Pruebas en la PC (sin placa) de striker_v3: el lector del protocolo UDP/JSON,
# el puente C de la maquina de modos, el modelo de pulsos de los ESC, las
# ordenes de prueba de motor y las metricas del escalon de velocidad (P5a). Necesita gcc y g++ (Linux, WSL o macOS con las
# herramientas de linea de comandos).
#
# Uso: firmware/apps/striker_v3/test/probar_en_pc.sh
set -euo pipefail

aqui="$(cd "$(dirname "$0")" && pwd)"
app="$(cd "$aqui/.." && pwd)"
core="$(cd "$app/../../components/striker_core/include" && pwd)"
bldc="$(cd "$app/../../components/actuators/bldc_pwm/include" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

banderas=(-Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer)

cc "${banderas[@]}" -std=c11 -I"$app/main" "$aqui/test_protocolo.c" "$app/main/protocolo.c" -lm \
    -o "$tmp/test_protocolo"
"$tmp/test_protocolo"

c++ "${banderas[@]}" -std=c++17 -fno-exceptions -fno-rtti -I"$app/main" -I"$core" \
    "$aqui/test_modos.cpp" "$app/main/modos.cpp" -o "$tmp/test_modos"
"$tmp/test_modos"

cc "${banderas[@]}" -std=c11 -I"$bldc" "$aqui/test_bldc.c" -lm -o "$tmp/test_bldc"
"$tmp/test_bldc"

cc "${banderas[@]}" -std=c11 -I"$app/main" "$aqui/test_prueba_motor.c" "$app/main/prueba_motor.c" \
    -o "$tmp/test_prueba_motor"
"$tmp/test_prueba_motor"

cc "${banderas[@]}" -std=c11 -I"$app/main" "$aqui/test_escalon.c" "$app/main/escalon.c" -lm \
    -o "$tmp/test_escalon"
"$tmp/test_escalon"
