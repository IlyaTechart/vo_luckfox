#!/bin/bash
# Build vo_desktop for the PC (WSL): system g++ and OpenCV, separate build folder desktop/build.
set -e
cd "$(dirname "$0")"
cmake -S . -B build
cmake --build build -j"$(nproc)"
