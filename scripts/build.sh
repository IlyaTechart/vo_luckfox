#!/bin/bash
# 1) Build: cross-compile for Luckfox (Debug by default).
set -e
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
./scripts/build_guard.py -- cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=cmake/luckfox.cmake -DCMAKE_BUILD_TYPE="${BUILD_TYPE:-Debug}"
exec ./scripts/build_guard.py -- cmake --build build
