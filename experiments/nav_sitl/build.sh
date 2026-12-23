#!/bin/bash
# Сборка копии алгоритмов и адаптера без изменения рабочих сборок.
set -euo pipefail
cd "$(dirname "$0")"
guard=../../scripts/build_guard.py
"$guard" --status
diff -qr ../../src ../vo/src
cmake -S ../vo/desktop -B build-reference -DCMAKE_BUILD_TYPE=Release
"$guard" -- cmake --build build-reference --target vo_replay mav_sync_test metric_track_test
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
python3 - <<'PY'
import json,pathlib
root=pathlib.Path.cwd().parent
for name in ['build','build-reference']:
    for unit in json.load(open(name+'/compile_commands.json')):
        if not pathlib.Path(unit['file']).resolve().is_relative_to(root):
            raise SystemExit(unit['file'])
for f in (root/'vo/src').rglob('*'):
    if f.is_symlink() and not f.resolve(strict=True).is_relative_to(root/'vo/src'):
        raise SystemExit(f)
PY
"$guard" -- cmake --build build
ctest --test-dir build-reference -R '^(metric_track|mav_sync)$' --output-on-failure
