#!/bin/sh
# Compila o shini_gw para o gateway CHL3200 (ARMv7, Cortex-A7) como binario estatico.
# Requisitos: git, cmake, python3 e o compilador zig (pip install ziglang).
set -e
cd "$(dirname "$0")/.."
O62_VER=v1.4.11
mkdir -p build

if [ ! -f build/open62541.c ]; then
    [ -d build/open62541 ] || git clone -q --depth 1 -b "$O62_VER" https://github.com/open62541/open62541.git build/open62541
    mkdir -p build/open62541/amalg
    (cd build/open62541/amalg && cmake .. -DUA_ENABLE_AMALGAMATION=ON -DUA_NAMESPACE_ZERO=REDUCED \
        -DUA_ENABLE_ENCRYPTION=OFF -DUA_ENABLE_SUBSCRIPTIONS=ON -DUA_ENABLE_DISCOVERY=OFF \
        -DUA_LOGLEVEL=300 -DCMAKE_BUILD_TYPE=MinSizeRel >/dev/null &&
        make open62541-amalgamation-source open62541-amalgamation-header >/dev/null)
    cp build/open62541/amalg/open62541.c build/open62541/amalg/open62541.h build/
fi

# Versao ARM para o gateway
python3 -m ziglang cc -target arm-linux-musleabihf -mcpu=cortex_a7 -static -Os -s -Wno-date-time \
    -Ibuild -o build/shini_gw src/shini_gw.c build/open62541.c
echo "ARM:  build/shini_gw"

# Versao do PC, para testar com o simulador
if [ "$1" = "--x86" ]; then
    gcc -O2 -Ibuild -o build/shini_gw_x86 src/shini_gw.c build/open62541.c -lpthread -lm
    echo "x86:  build/shini_gw_x86"
fi
