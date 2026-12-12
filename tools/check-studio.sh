#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p runs
out=$(mktemp -d runs/studio-check.XXXXXXXX)
echo "Results in $out"
for mode in selftest physics-test gradcheck course-test traffic-test; do
  if [[ "$mode" == traffic-test ]]; then
    build-dev/fsdsim "$mode" --seed 3 > "$out/$mode.log"
  else
    build-dev/fsdsim "$mode" > "$out/$mode.log"
  fi
  tail -1 "$out/$mode.log"
done
build-dev/fsdsim course --kind all --seeds 1054-1054 --km 3 --log > "$out/drive.log"
tail -1 "$out/drive.log"
for n in a b; do
  build-dev/fsd-reel mountain 1054 dry 260 3 640 0 "$out/$n" > "$out/$n.rgba"
done
for suffix in csv f32 rgba; do cmp "$out/a.$suffix" "$out/b.$suffix"; done
test "$(wc -c < "$out/a.rgba")" -eq 2764800
test "$(wc -c < "$out/a.f32")" -eq 28800
echo "PASS. Two independent runs have identical pixels, audio and telemetry."
if [[ -f build-dev/web/drive.js ]] && command -v node >/dev/null; then
  FRAME_OUT="$out/browser.rgba" node web/test.cjs
  if [[ -f build-dev/web/Aster-Sim.html ]]; then node web/observer-test.cjs; fi
  if node -e 'require.resolve("jsdom")' 2>/dev/null; then node web/ui-test.cjs; fi
fi
