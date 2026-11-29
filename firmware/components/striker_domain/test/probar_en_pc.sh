#!/usr/bin/env bash
# Pruebas en la PC (sin placa) de striker_domain. Necesita g++ (Linux, WSL o
# macOS con las herramientas de linea de comandos).
#
# Uso: firmware/components/striker_domain/test/probar_en_pc.sh
set -euo pipefail

aqui="$(cd "$(dirname "$0")" && pwd)"
dom="$(cd "$aqui/.." && pwd)"
core="$(cd "$dom/../striker_core/include" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

banderas=(-std=c++17 -Wall -Wextra -Wshadow -Wconversion -Werror -O1 -g -fno-exceptions -fno-rtti
          -fsanitize=address,undefined -fno-omit-frame-pointer)

c++ "${banderas[@]}" -I"$core" -I"$dom/include" "$aqui/prueba_encoder_velocity.cpp" \
    "$dom/src/encoder_velocity.cpp" -o "$tmp/prueba_encoder_velocity"
"$tmp/prueba_encoder_velocity"

c++ "${banderas[@]}" -I"$core" -I"$dom/include" "$aqui/prueba_gyro_heading.cpp" \
    "$dom/src/gyro_heading.cpp" -o "$tmp/prueba_gyro_heading"
"$tmp/prueba_gyro_heading"
