#!/bin/bash
# 1) Build: cross-compile for Luckfox (Debug by default).
set -e
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=cmake/luckfox.cmake -DCMAKE_BUILD_TYPE=${BUILD_TYPE:-Debug}
cmake --build build -j"$(nproc)"
