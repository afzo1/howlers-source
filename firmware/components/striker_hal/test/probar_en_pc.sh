#!/usr/bin/env bash
# Pruebas en la PC (sin placa) de striker_hal: el programa del ULP
# (ulp/ulp_main.c) con un reloj simulado. Necesita gcc (Linux, WSL o macOS con
# las herramientas de linea de comandos).
#
# Uso: firmware/components/striker_hal/test/probar_en_pc.sh
set -euo pipefail

aqui="$(cd "$(dirname "$0")" && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

banderas=(-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer)

cc "${banderas[@]}" -I"$aqui/sustitutos" "$aqui/prueba_ulp.c" -o "$tmp/prueba_ulp"
"$tmp/prueba_ulp"
