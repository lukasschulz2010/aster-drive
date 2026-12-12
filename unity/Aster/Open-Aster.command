#!/bin/bash
set -eu
cd "$(dirname "$0")"
editor="${UNITY_EDITOR:-/Applications/Unity/Hub/Editor/6000.6.9f1/Unity.app/Contents/MacOS/Unity}"
exec "$editor" -projectPath "$PWD" -executeMethod AsterChecks.Play
