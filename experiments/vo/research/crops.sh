#!/bin/bash
# @file crops.sh
# @brief Сохранить пять областей без ресайза и преобразования яркости. Запуск из experiments/vo.
set -euo pipefail
export D="$PWD/desktop/logs/five"
mkdir -p "$D"
for k in "${@:-16}"; do
  case "$k" in
    16) mask='16_16*023*';;
    04) mask='04_*003*';;
    10) mask='10_*003*';;
    022|023) mask="03_*_${k}_*";;
    *) exit 2;;
  esac
  input=(../../video/flights/2026-12-$mask/video.mp4)
  test "${#input[@]}" = 1
  file="$D/$k.y5"
  count=$(wc -l < "../../desktop/logs/goal_3pct/_cache/$(basename "$(dirname "${input[0]}")")/meta.txt")
  test -s "$file" || ffmpeg -nostdin -v error -y -threads 2 -i "${input[0]}" -filter_complex_threads 1 -filter_complex \
  '[0:v]split=5[a][b][c][d][e];[a]crop=184:156:868:462[A];[b]crop=184:156:388:192[B];[c]crop=184:156:1348:192[C];[d]crop=184:156:388:732[D];[e]crop=184:156:1348:732[E];[A][B][C][D][E]vstack=inputs=5,extractplanes=y' \
  -fps_mode passthrough -threads 1 -pix_fmt gray -f rawvideo "$file.part"
  if test -f "$file.part"; then
    test "$(stat -c %s "$file.part")" = "$((184*156*5*count))"
    mv "$file.part" "$file"
  fi
  test "$(stat -c %s "$file")" = "$((184*156*5*count))"
  echo "$k $count готово"
done
