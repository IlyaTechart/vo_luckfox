#!/usr/bin/env bash
# Бортовой A/B для записи 008. Запускать из Linux на ПК с подключённой по USB платой.
set -eu -o pipefail
experiment=$(cd "$(dirname "$0")" && pwd)
project=$(cd "$experiment/../.." && pwd)
video="$project/video/flights/2026-11-24_16-39-12__008_0101_1203/video.mp4"
usb_host=luckfox-usb
usb_ip=172.32.0.93
port=19008
build_dir=$(mktemp -d)
remote_dir=$(ssh "$usb_host" 'mktemp -d /root/vo-ab008-XXXXXX')
printf 'Рабочий каталог платы %s\n' "$remote_dir"
python3 "$experiment/metadata.py"
python3 "$experiment/build.py" prepare_board "$build_dir/prep"
python3 "$experiment/build.py" replay_board "$build_dir/replay"
scp -O "$build_dir/prep" "$build_dir/replay" "$experiment/meta.txt" "$experiment/laser.txt" "$project/vo.cfg" "$usb_host:$remote_dir/"
ssh "$usb_host" "cd '$remote_dir' && set -o pipefail && socat -u -b 131072 TCP4-LISTEN:$port,bind=$usb_ip,reuseaddr STDOUT | ./prep >rockit.log 2>prep.log" &
listener=$!
# Считываем состояние сокета, пробное соединение заняло бы единственный accept.
ready=0
for ((attempt=0; attempt<20; ++attempt)); do
    if ssh "$usb_host" "awk '\$2==\"5D0020AC:4A40\" && \$4==\"0A\" {ok=1} END {exit !ok}' /proc/net/tcp"; then
        ready=1
        break
    fi
    kill -0 "$listener" || exit 1
    sleep .25
done
((ready)) || exit 1
ffmpeg -nostdin -loglevel error -i "$video" -an \
    -vf 'select=lte(n\,2970)+gte(n\,4500),extractplanes=y' -fps_mode passthrough \
    -c:v rawvideo -pix_fmt gray -f rawvideo "tcp://$usb_ip:$port"
wait "$listener"
ssh "$usb_host" "cd '$remote_dir' && grep -qx 'complete 10274' prep.log && ./replay 64 >track64.csv && ./replay 128 >track128.csv"
for width in 64 128; do
    scp -O "$usb_host:$remote_dir/track$width.csv" "$usb_host:$remote_dir/time$width.csv" "$experiment/"
done
"$project/tools/webui/.venv/bin/python" "$experiment/score.py"
# Удаляем только временные файлы этого завершённого прогона.
ssh "$usb_host" "cd '$remote_dir' && rm prep replay meta.txt laser.txt vo.cfg rockit.log prep.log copy64.bin copy128.bin track64.csv track128.csv time64.csv time128.csv && cd / && rmdir '$remote_dir'"
rm "$build_dir/prep" "$build_dir/prep.o" "$build_dir/replay" "$build_dir/replay.o"
rmdir "$build_dir"
