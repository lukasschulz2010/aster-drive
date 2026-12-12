#!/usr/bin/env bash
# Render a continuous 20 s development drive with five views and a synchronized soundtrack.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p runs
out=${1:-runs/studio-film-$(date +%Y%m%d-%H%M%S)}
mkdir "$out" || { echo "Choose an unused output directory." >&2; exit 1; }
work=$(mktemp -d "$out/work.XXXXXXXX")
trap 'rm -f "$work/drive.csv" "$work/drive.f32" "$work/picture.mp4"; rmdir "$work"' EXIT
command -v ffmpeg >/dev/null
bin=${FSD_BUILD:-build-dev}/fsd-reel
test -x "$bin"
"$bin" mountain 1054 dry 171 400 2560 5 "$work/drive" |
  ffmpeg -v error -f rawvideo -pix_fmt rgba -s 2560x1440 -framerate 20 -i - -an \
    -vf 'scale=1920:1080:flags=lanczos,format=yuv420p' -c:v libx264 -threads 4 -preset fast -crf 16 "$work/picture.mp4"
test "$(wc -l < "$work/drive.csv")" -eq 401
test "$(wc -c < "$work/drive.f32")" -eq 3840000
ffmpeg -v error -n -i "$work/picture.mp4" -f f32le -ar 48000 -ac 1 -i "$work/drive.f32" \
  -af 'afade=t=in:d=0.25,afade=t=out:st=19.5:d=0.5' -c:v copy -c:a aac -b:a 160k -movflags +faststart "$out/Aster-Drive.mp4"
cp "$work/drive.csv" "$out/Drive.csv"
