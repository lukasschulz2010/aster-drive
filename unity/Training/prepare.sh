#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
out=unity/Aster/Assets/Resources
mkdir -p "$out" build-dev
cmake -S . -B build-dev -DCMAKE_BUILD_TYPE=Release
cmake --build build-dev --target fsdcore -j4
flags=()
if [[ $(uname) == Darwin ]]; then flags=(-framework Accelerate); fi
c++ -O3 -std=c++20 -Isrc/core -Isrc/studio unity/Training/export.cpp build-dev/libfsdcore.a build-dev/libfsddyn.a "${flags[@]}" -o build-dev/export-map
build-dev/export-map > "$out/Metro.json"
python3 - "$out" <<'PY'
import hashlib, sys
from pathlib import Path
model = Path("models/dagger4.bin").read_bytes()
assert hashlib.sha256(model).hexdigest() == "bae161103e3d1447fc6be83e0fcd502c0bb267a184354f641938d5682dd546f7"
(Path(sys.argv[1])/"Camera.bytes").write_bytes(model[16:])
PY
python3 unity/Training/convert_car.py
