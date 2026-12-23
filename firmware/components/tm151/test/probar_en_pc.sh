#!/usr/bin/env bash
# Prueba en la PC (sin placa) de las tramas de la TM151: compara
# src/tm151_protocolo.c con la biblioteca EasyProfile del fabricante (copia en easyprofile/).
# Necesita gcc (Linux, WSL o macOS con las herramientas de linea de comandos).
#
# Uso: firmware/components/tm151/test/probar_en_pc.sh
set -euo pipefail

aqui="$(cd "$(dirname "$0")" && pwd)"
comp="$(cd "$aqui/.." && pwd)"
fab="$aqui/easyprofile"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

banderas=(-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer)
# Los tipos del fabricante, con stdint (ver compat/tipos_easyprofile.h).
tipos=(-include "$aqui/compat/tipos_easyprofile.h")

# Biblioteca del fabricante: tal cual, sin avisos (no es codigo nuestro).
for f in EasyProfile EasyProtocol EasyObjectDictionary EasyQueue; do
    cc "${banderas[@]}" -std=gnu99 -w "${tipos[@]}" -I"$fab/include" -c "$fab/$f.c" -o "$tmp/$f.o"
done

cc "${banderas[@]}" -std=c11 -Wall -Wextra -Werror -I"$comp/include" -c "$comp/src/tm151_protocolo.c" \
    -o "$tmp/tm151_protocolo.o"
cc "${banderas[@]}" -std=c11 -Wall -Wextra -Werror "${tipos[@]}" -I"$comp/include" -I"$fab/include" \
    -c "$aqui/prueba_protocolo.c" -o "$tmp/prueba_protocolo.o"
cc "${banderas[@]}" "$tmp"/*.o -lm -o "$tmp/prueba_protocolo"
"$tmp/prueba_protocolo"
