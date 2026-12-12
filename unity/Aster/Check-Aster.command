#!/bin/bash
set -eu
cd "$(dirname "$0")"
editor="${UNITY_EDITOR:-/Applications/Unity/Hub/Editor/6000.6.9f1/Unity.app/Contents/MacOS/Unity}"
mkdir -p Logs
log="$PWD/Logs/Drive-$(date +%Y%m%d-%H%M%S).log"
echo "Unity log at $log"
"$editor" -batchmode -nographics -quit -projectPath "$PWD" -executeMethod AsterChecks.Smoke -logFile "$log" "$@" || { tail -40 "$log";exit 1; }
grep 'ASTER .* PASS' "$log"
