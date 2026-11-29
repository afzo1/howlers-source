#!/usr/bin/env bash
# Prueba en la PC (sin placa) de los mensajes del cliente de autotuning (P5b).
# Necesita gcc. Uso: firmware/components/comms/autotune_client/test/probar_en_pc.sh
set -euo pipefail

aqui="$(cd "$(dirname "$0")" && pwd)"
comp="$(cd "$aqui/.." && pwd)"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

cc -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -I"$comp/include" \
    "$aqui/prueba_proto.c" "$comp/autotune_proto.c" -o "$tmp/prueba_proto"
"$tmp/prueba_proto" "$@"
