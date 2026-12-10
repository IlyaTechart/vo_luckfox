#!/usr/bin/env bash
# Сборка только ПК-эксперимента. Запуск из корня проекта.
set -eu
dir=experiments/phase_stride
cc -O2 -c src/hw/m01_scale.c -o "$dir/scale.o"
g++ -O2 -std=c++17 -ffunction-sections -fdata-sections -Wl,--gc-sections \
  -DVO_PHASE_TRACE -DVO_PHASE_ORTHO -Isrc/vo_phase -Isrc/vo -Isrc/hw -Isrc/debug \
  "$dir/replay.cpp" src/vo_phase/{tracker,phase_masked,ortho,phase_trace}.cpp \
  src/vo_klt/lens.cpp src/vo/metric_track.cpp "$dir/scale.o" \
  $(pkg-config --cflags --libs opencv4) -pthread -o "$dir/replay"
