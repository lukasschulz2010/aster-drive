#!/usr/bin/env bash
# Native viewer for macOS.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"
export FSD_STUDIO=1
base="$PWD"
mode=${1:-mountain}
if [[ "$mode" = web ]]; then
  if [[ -f Aster-Drive.html ]]; then exec open Aster-Drive.html; fi
  exec open build-dev/web/Aster-Neural.html
fi
cmake -S . -B build-dev -DCMAKE_BUILD_TYPE=Release
cmake --build build-dev --target fsdsim fsd-reel -j 4
case "$mode" in
  mountain) exec build-dev/fsdsim course-drive --seed 1054 --kind mountain --car sedan --weather dry ;;
  city) exec build-dev/fsdsim drive --seed 1010 --car sedan --rules 6 ;;
  network)
    net="$base/models/course4.bin"
    test -f "$net" || { echo "Missing course checkpoint." >&2; exit 1; }
    exec build-dev/fsdsim course-drive --seed 1054 --mix --net "$net" ;;
  city-network)
    net="$base/models/dagger4.bin"
    test -f "$net" || { echo "Missing city checkpoint." >&2; exit 1; }
    exec build-dev/fsdsim drive --seed 1010 --net "$net" ;;
  check) exec bash tools/check-studio.sh ;;
  *) echo "Use mountain, city, network, city-network, web or check." >&2; exit 2 ;;
esac
