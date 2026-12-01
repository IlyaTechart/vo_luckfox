#!/bin/bash
set -eu
cd "$(dirname "$0")"
mkdir -p .build
export TMPDIR="$PWD/.build"
r=../..
c=( -std=c++17 -O2 )
g++ "${c[@]}" $(pkg-config --cflags opencv4) -I"$r/src/vo" -I"$r/src/hw" -I"$r/src/debug" -I"$r/desktop" current.cpp "$r"/src/vo/{tracker,metric_track,phase_masked,motion,feature_grid,conditions}.cpp "$r"/src/debug/overlay.cpp "$r"/src/hw/m01_scale.c "$r"/desktop/{hw_stubs,board_timing}.cpp $(pkg-config --libs opencv4) -pthread -o .build/current
v=../vo
g++ "${c[@]}" $(pkg-config --cflags opencv4) -I"$v/src/vo" -I"$v/src/debug" -I"$v/src/hw" -I"$v/desktop" ../flight008_segment/measure.cpp "$v/src/vo/phase_masked.cpp" "$v/desktop/board_timing.cpp" -lopencv_core -lopencv_imgproc -o .build/measure
