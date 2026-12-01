#!/usr/bin/env bash
# Сравнить бортовые исходники на ПК по одинаковым кадрам полёта 008.
# Аргумент — новый каталог для CSV, ролика и промежуточных файлов.
set -euo pipefail
dest=$(realpath -m "${1:?Укажите новый каталог результатов}")
mkdir "$dest"
cd "$(dirname "$0")/../.."
root=$PWD
flight=(video/flights/*__008_0101_1203)
flight=$(realpath "${flight[0]}")
bench="$root/experiments/flight008_phase_sizes"
sources=("$bench/replay_board.cpp" src/vo_phase/{tracker,phase_masked}.cpp
         src/vo/metric_track.cpp src/hw/m01_scale.c src/debug/overlay.cpp)
for mode in phase ccorr; do
    out="$dest/$mode"
    mkdir "$out"
    variant=()
    if [[ $mode == ccorr ]]; then variant=(-DVO_USE_CCORR src/vo_ccorr/ccorr.cpp); fi
    g++ -O2 -std=c++17 -Isrc/{vo_ccorr,vo,hw,debug} $(pkg-config --cflags opencv4) \
        "${sources[@]}" "${variant[@]}" $(pkg-config --libs opencv4) -pthread -o "$out/replay"
    awk '($1>=1050 && $1<=2970) || ($1>=6300 && $1<=7800)' "$bench/meta.txt" > "$out/meta.txt"
    ln -s "$flight/vo.cfg" "$bench/laser.txt" "$out/"
    (
        cd "$out"
        preview=()
        if [[ $mode == ccorr ]]; then preview=(preview.nv12); fi
        ffmpeg -nostdin -loglevel error -i "$flight/video.mp4" \
            -vf "select='between(n,1050,2970)+between(n,6300,7800)',extractplanes=y" \
            -frames:v 3422 -fps_mode passthrough -pix_fmt gray -f rawvideo - |
            ./replay 64 --cpu-y "${preview[@]}" >track.csv
        if [[ $mode == ccorr ]]; then
            ffmpeg -nostdin -loglevel error -f rawvideo -pixel_format nv12 -video_size 960x540 \
                -framerate 30 -i preview.nv12 -c:v libx264 -crf 22 -pix_fmt yuv420p -movflags +faststart preview.mp4
            rm preview.nv12
        fi
    )
done
python=${PYTHON:-python3}
if [[ -z ${PYTHON:-} && -x tools/webui/.venv/bin/python ]]; then python=tools/webui/.venv/bin/python; fi
"$python" experiments/ccorr/compare_gps.py "$dest" | tee "$dest/metrics.csv"
