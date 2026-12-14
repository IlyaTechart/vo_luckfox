#!/bin/bash
# Build vo_desktop for the PC (WSL): system g++ and OpenCV, separate build folder desktop/build.
set -e
cd "$(dirname "$0")"
../scripts/build_guard.py -- cmake -S . -B build
exec ../scripts/build_guard.py -- cmake --build build
