#!/usr/bin/env bash
# Повторить сравнение по USB на свободной плате без запуска служб камеры.
set -euo pipefail
exp=$(cd "$(dirname "$0")" && pwd)
project=$(cd "$exp/../.." && pwd)
cd "$project"
data=experiments/flight008_phase_sizes
video=video/flights/2026-11-24_16-39-12__008_0101_1203/video.mp4
work=$(mktemp -d)
g++ -O2 -Isrc/vo "$exp/prepare.cpp" $(pkg-config --cflags --libs opencv4) -o "$work/prepare"
ffmpeg -nostdin -v error -threads 4 -i "$video" -vf 'select=lte(n\,2970)+gte(n\,4500),extractplanes=y' \
    -fps_mode passthrough -pix_fmt gray -f rawvideo - | "$work/prepare" "$work/copy64.bin" "$work/copy240.bin"
python3 "$exp/build.py" "$work"
remote=$(ssh luckfox-usb 'mktemp -d /tmp/arps008.XXXXXX')
scp -q -O "$work/replay" "$exp/replay.cfg" "luckfox-usb:$remote/"
scp -q -O "$data/laser.txt" "$data/meta.txt" "luckfox-usb:$remote/"
ssh luckfox-usb "cd '$remote' && mv replay.cfg vo.cfg"
for width in 64 240; do
    ssh -T luckfox-usb "cd '$remote' && ./replay $width" < "$work/copy$width.bin" > "$work/track$width.csv"
    scp -q -O "luckfox-usb:$remote/time$width.csv" "$work/"
done
cp "$work"/{time,track}{64,240}.csv "$exp/"
tools/webui/.venv/bin/python "$exp/score_tracks.py"
ssh luckfox-usb "cd '$remote' && rm replay vo.cfg laser.txt meta.txt time64.csv time240.csv && cd / && rmdir '$remote'"
rm -r -- "$work"
