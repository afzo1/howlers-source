#!/usr/bin/env bash
# Pruebas en la PC (sin placa) de striker_v3: el lector del protocolo UDP/JSON
# y el puente C de la maquina de modos. Necesita gcc y g++ (Linux, WSL o
# macOS con las herramientas de linea de comandos).
#
# Uso: firmware/apps/striker_v3/test/probar_en_pc.sh
set -euo pipefail

aqui="$(cd "$(dirname "$0")" && pwd)"
app="$(cd "$aqui/.." && pwd)"
core="$(cd "$app/../../components/striker_core/include" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

banderas=(-Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer)

cc "${banderas[@]}" -std=c11 -I"$app/main" "$aqui/test_protocolo.c" "$app/main/protocolo.c" -lm \
    -o "$tmp/test_protocolo"
"$tmp/test_protocolo"

c++ "${banderas[@]}" -std=c++17 -fno-exceptions -fno-rtti -I"$app/main" -I"$core" \
    "$aqui/test_modos.cpp" "$app/main/modos.cpp" -o "$tmp/test_modos"
"$tmp/test_modos"
