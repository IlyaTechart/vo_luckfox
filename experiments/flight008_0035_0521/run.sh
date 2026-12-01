#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p .build
export TMPDIR="$PWD/.build"
v=../vo
g++ -std=c++17 -O2 -I"$v/src/vo" -I"$v/src/debug" -I"$v/src/hw" -I"$v/desktop" $(pkg-config --cflags opencv4) ../flight008_segment/measure.cpp "$v/src/vo/phase_masked.cpp" "$v/desktop/board_timing.cpp" -lopencv_core -lopencv_imgproc -o .build/measure
python3 prepare.py
flight=../flights/2026-11-24_16-39-12__008_0101_1203
ffmpeg -nostdin -v error -ss 35 -i "$flight/video.mp4" -frames:v 8581 -vf extractplanes=y -threads 1 -pix_fmt gray -f rawvideo pipe:1 | .build/measure .build/attitudes.csv steps.csv "$(cat .build/focal)" 1
python3 compare.py
