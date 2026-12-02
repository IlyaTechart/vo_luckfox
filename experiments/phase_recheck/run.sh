#!/usr/bin/env bash
# Запуск из любой папки. Аргумент — новый каталог для результатов на ПК.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
mkdir "${1:?Укажите новый каталог результатов}"
cd "$1"
flight="$root/video/flights/2026-12-02_13-01-07__001_0101_1204"
mkdir -p src/vo_phase experiments/flight008_phase_sizes
for source in tracker phase_masked; do
    git -C "$root" show "81abd2f1459e7be7bf58ac7417e60d038e51e2c2:src/vo_phase/$source.cpp" > "src/vo_phase/$source.cpp"
done
cp "$root/experiments/flight008_phase_sizes/replay_board.cpp" experiments/flight008_phase_sizes/
patch -s -p1 < "$here/replay.patch"
flags=(-O3 -std=c++17 -I"$root/src/vo_phase" -I"$root/src/vo" -I"$root/src/hw" -I"$root/src/debug")
read -ra opencv <<< "$(pkg-config --libs --cflags opencv4)"
g++ "${flags[@]}" "$here/prepare.cpp" "${opencv[@]}" -o prepare
g++ "${flags[@]}" -ffunction-sections -fdata-sections -Wl,--gc-sections src/vo_phase/*.cpp \
    experiments/flight008_phase_sizes/replay_board.cpp "$root/src/vo/metric_track.cpp" \
    "$root/src/hw/m01_scale.c" "$root/src/debug/overlay.cpp" "${opencv[@]}" -o replay
ffmpeg -nostdin -loglevel error -i "$flight/video.mp4" -vf extractplanes=y -f rawvideo -pix_fmt gray - | ./prepare > copy64.bin
python3 "$here/metadata.py" "$flight"
cp "$flight/vo.cfg" .
for variant in 0 1 2; do
    VARIANT=$variant ./replay 64 > "track$variant.csv"
    mv time64.csv "timing$variant.csv"
done
