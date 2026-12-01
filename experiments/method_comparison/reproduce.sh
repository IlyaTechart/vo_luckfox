#!/usr/bin/env bash
# Воспроизведение полного опыта. Изображения и сборки хранятся во временном каталоге.
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
cd "$root"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir -p "$work/train" "$here/results"
scores="$root/tools/webui/.venv/bin/python"
meta="$root/experiments/results/input.csv"
flight="$root/video/flights/001_0101_1203"
python3 "$here/verify_inputs.py"
cmake -S experiments/replay -B "$work/control" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/control" --target baseline -j4
cmake -S "$here" -B "$work/methods" -DCMAKE_BUILD_TYPE=Release
cmake --build "$work/methods" -j4
ctest --test-dir "$work/methods" --output-on-failure
decode() {
    ffmpeg -v error -nostdin -ss 420 -i "$flight/video.mp4" -map 0:v:0 -frames:v 6816 -pix_fmt gray -threads 1 -f rawvideo pipe:1
}
decode | "$work/control/baseline" "$meta" "$flight/vo.cfg" > "$here/results/baseline.csv"
hfov=$(awk '$1=="-cam-hfov"{print $2}' "$flight/vo.cfg")
tau=$(awk '$1=="-tilt-filter-ms"{print $2}' "$flight/vo.cfg")
decode | "$work/methods/prepare_pairs" "$meta" "$work/pairs.bin" "$work/pairs.csv" "$hfov" "$tau"
for method in orb zncc ecc farneback dis; do
    pids=()
    for variant in 0 1 2 3 4 5; do
        "$work/methods/$method" "$work/pairs.bin" "$work/pairs.csv" "$variant" 3601 "$work/train/$method-$variant.csv" &
        pids+=("$!")
    done
    # wait без аргумента не передаёт коды ошибок отдельных процессов.
    for pid in "${pids[@]}"; do wait "$pid"; done
done
"$scores" "$here/score.py" fit "$work/train"
for method in orb zncc ecc farneback dis; do
    variant=$(python3 -c 'import json,sys;print(json.load(open(sys.argv[1]))["choice"][sys.argv[2]])' "$here/results/selection.json" "$method")
    "$work/methods/$method" "$work/pairs.bin" "$work/pairs.csv" "$variant" 6816 "$here/results/$method.csv"
done
"$scores" "$here/score.py" report
