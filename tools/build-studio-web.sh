#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
out=build-dev/web
mkdir -p "$out/headers"
include=${RAYLIB_INCLUDE:-$(pkg-config --variable=includedir raylib)}
for h in raylib.h raymath.h rlgl.h; do cp "$include/$h" "$out/headers/"; done
python3 tools/bake_aster.py assets/Aster-FSD.glb "$out/aster.inc"
export EMCC_CORES=4
em++ -O3 -std=c++20 -ffunction-sections -fdata-sections -I"$out/headers" -I"$out" \
  -Isrc/core -Isrc/dyn -Isrc/app -Isrc/studio web/bridge.cpp src/dyn/*.cpp \
  src/core/{net,gemm,car,course,course_drive,dyncar,world,city,route}.cpp src/app/course_render.cpp \
  src/studio/{frame,fit,car}.cpp --no-entry -sMODULARIZE=1 -sEXPORT_NAME=createAster \
  -sENVIRONMENT=web,worker,node -sSINGLE_FILE=1 -sFILESYSTEM=0 -sALLOW_MEMORY_GROWTH=1 \
  -sINITIAL_MEMORY=67108864 -sEXPORTED_RUNTIME_METHODS=HEAPU8,HEAPF32 -o "$out/drive.js"
python3 web/bundle.py
