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

# PidExt contra pid_ext.c del banco, compilado tal cual (en C).
banco="$(cd "$dom/../control/pid_lib/autotuning_rnn" && pwd)"
cc -std=gnu99 -O1 -g -w -fsanitize=address,undefined -fno-omit-frame-pointer -I"$banco/include" \
    -c "$banco/pid_ext.c" -o "$tmp/pid_ext_banco.o"
c++ "${banderas[@]}" -I"$core" -I"$dom/include" -I"$banco/include" -c "$aqui/prueba_pid_ext.cpp" \
    -o "$tmp/prueba_pid_ext.o"
c++ "${banderas[@]}" -I"$core" -I"$dom/include" -c "$dom/src/pid_ext.cpp" -o "$tmp/pid_ext.o"
c++ "${banderas[@]}" "$tmp/prueba_pid_ext.o" "$tmp/pid_ext.o" "$tmp/pid_ext_banco.o" -o "$tmp/prueba_pid_ext"
"$tmp/prueba_pid_ext"

# Trayectoria de excitación del autotuning (P5b): contra mov_calculation.c del banco.
banco_mov="$(cd "$dom/../../apps/bench_pid_autotuning/main" && pwd)"
cc -std=gnu99 -O1 -g -w -fsanitize=address,undefined -fno-omit-frame-pointer -I"$banco_mov/include" \
    -I"$aqui/sustitutos_banco" -c "$banco_mov/mov_calculation.c" -o "$tmp/mov_calculation_banco.o"
cc -std=gnu99 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$banco_mov/include" -I"$aqui/sustitutos_banco" -c "$aqui/banco_trayectoria.c" -o "$tmp/banco_trayectoria.o"
c++ "${banderas[@]}" -I"$core" -I"$dom/include" "$aqui/prueba_excitation_trajectory.cpp" \
    "$dom/src/excitation_trajectory.cpp" "$tmp/mov_calculation_banco.o" "$tmp/banco_trayectoria.o" \
    -o "$tmp/prueba_excitation_trajectory"
"$tmp/prueba_excitation_trajectory"

# Detector de atasco (P5b): casos a mano y el bloqueo real de la rueda L en la guía 11.
c++ "${banderas[@]}" -I"$core" -I"$dom/include" "$aqui/prueba_stall_detector.cpp" \
    "$dom/src/stall_detector.cpp" "$dom/src/pid_ext.cpp" "$dom/src/excitation_trajectory.cpp" \
    -o "$tmp/prueba_stall_detector"
"$tmp/prueba_stall_detector" "$aqui/datos/atasco_guia11_rueda_l.csv"

# Navegación (P6b): cinemática (contra cal_lin_to_ang_velocity de mov_calculation.c,
# ya compilado arriba), EKF, rutas, seguidor y las rutas del plan en lazo cerrado.
c++ "${banderas[@]}" -I"$core" -I"$dom/include" "$aqui/prueba_navegacion.cpp" \
    "$dom/src/omni_kinematics.cpp" "$dom/src/pose_ekf.cpp" "$dom/src/route_trajectory.cpp" \
    "$dom/src/pose_tracker.cpp" "$tmp/mov_calculation_banco.o" -o "$tmp/prueba_navegacion"
"$tmp/prueba_navegacion"
