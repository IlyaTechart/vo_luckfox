#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p .build
export TMPDIR="$PWD/.build"
flight=../flights/2026-11-24_16-39-12__008_0101_1203
v=../vo
# Один декодированный кадр на исходный индекс, без потерь в канале яркости.
ffmpeg -y -nostdin -loglevel error -threads 3 -i "$flight/video.mp4" -vf "select='between(n,1050,2970)+between(n,4500,9630)',setpts=N/(30*TB)" -frames:v 7052 -an -c:v libx264 -threads 4 -preset ultrafast -crf 0 -movflags +faststart cut.mp4
g++ -std=c++17 -O2 -I"$v/src/vo" -I"$v/src/debug" -I"$v/src/hw" -I"$v/desktop" $(pkg-config --cflags opencv4) ../flight008_segment/measure.cpp "$v/src/vo/phase_masked.cpp" "$v/desktop/board_timing.cpp" -lopencv_core -lopencv_imgproc -o .build/measure
python3 ../flight008_0035_0521/prepare.py
for spec in '1050 2970 0 1921' '4500 9630 64.033333 5131'; do
    read -r first last seek count <<< "$spec"
    awk -F, -v a="$first" -v b="$last" '$1>=a && $1<=b' .build/attitudes.csv > ".build/poses_$first.csv"
    ffmpeg -nostdin -v error -ss "$seek" -i cut.mp4 -frames:v "$count" -vf extractplanes=y -threads 1 -pix_fmt gray -f rawvideo pipe:1 | .build/measure ".build/poses_$first.csv" "steps_$first.csv" "$(cat .build/focal)" 1
done
PYTHONDONTWRITEBYTECODE=1 python3 evaluate.py
ffmpeg -y -nostdin -v error -threads 4 -i cut.mp4 -vf scale=1280:-2 -threads 4 -c:v libx264 -preset veryfast -crf 20 -movflags +faststart preview.mp4
