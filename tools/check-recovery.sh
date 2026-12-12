#!/usr/bin/env bash
# Execute against an already compiled WebAssembly build. No original checkpoints are changed.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p runs
test -s build-dev/web/Aster-City.html
node web/manoeuvre-test.cjs
CITY_LONG=1 node web/city-test.cjs
node web/train-test.cjs
if [[ "${1:-}" == --route-training ]]; then ROUTE_TRAIN=1 node web/train-test.cjs; fi
if node -e 'require.resolve("jsdom")' 2>/dev/null; then
  CITY_UI=1 TRAIN_UI=1 node web/ui-test.cjs
else
  echo 'DOM checks skipped because jsdom is unavailable.'
fi
