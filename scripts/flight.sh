#!/bin/bash
# 13) Flight recording on the board (autonomous, no laptop in the air). Board side: scripts/board/flight_run.sh.
#     Usage: ./scripts/flight.sh install   — copy vo, mav_test, vo.cfg, flight_run.sh and the autostart script to the board
#            ./scripts/flight.sh on        — start the recorder now and on every power-on
#            ./scripts/flight.sh off       — no autostart; also stops a recording that is running now
#            ./scripts/flight.sh start     — start recording now (once Linux uptime reaches 10 s) — for a test
#            ./scripts/flight.sh stop      — stop the recording now
#            ./scripts/flight.sh status    — autostart on/off, running or not, free space, last flight, log
#            ./scripts/flight.sh list      — flights on the board: duration, OK %, size
#            ./scripts/flight.sh get [N]   — copy flight N (default: last) to video/flights/ and make an .mp4 to watch
#            ./scripts/flight.sh rm N|all  — delete flight N (or all) on the board; the one being recorded now is kept
#            ./scripts/flight.sh render N  — (re)build video_debug.mp4 of a downloaded flight (points.bin + camera video)
#     Board: USB (luckfox-usb) if reachable, else Wi-Fi.
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
if ping -c 1 -W 1 172.32.0.93 > /dev/null 2>&1; then H=luckfox-usb; else H=$BOARD; fi
SSHB="ssh $SSH_OPTS $H"

board_name_re='[0-9]{3}_[0-9]{4}_[0-9]{4}'
download_name_re="[0-9]{4}-[0-9]{2}-[0-9]{2}_[0-9]{2}-[0-9]{2}-[0-9]{2}__${board_name_re}(-[0-9]+)?"

case "$1" in
install)
    [ -f build/vo ] || { echo "build/vo not found: BUILD_TYPE=Release ./scripts/build.sh"; exit 1; }
    # остановить запись и дождаться, пока vo выйдет (иначе файл программы занят и не перезаписывается)
    $SSHB sh -s < scripts/board/flight_control.sh || exit 1
    "$PROJECT_DIR/scripts/send_services.sh" "$H" &&
    scp -q $SSH_OPTS build/vo build/mav_test build/m01_test vo.cfg scripts/board/flight_run.sh scripts/board/flight_control.sh $H:/userdata/ &&
    scp -q $SSH_OPTS scripts/board/S99vo_flight $H:/etc/init.d/S99vo_flight &&
    $SSHB "chmod +x /userdata/vo /userdata/m01_test /userdata/mav_test /userdata/flight_run.sh /userdata/flight_control.sh /etc/init.d/S99vo_flight; mkdir -p /flights; sync" &&
    echo "installed on $H (autostart: ./scripts/flight.sh on)"
    ;;
on)
    $SSHB sh -s -- on < scripts/board/flight_control.sh && echo "autostart ON, recorder active"
    ;;
off)
    $SSHB sh -s -- off < scripts/board/flight_control.sh && echo "autostart OFF, recording stopped"
    ;;
start)
    $SSHB sh -s -- start < scripts/board/flight_control.sh
    ;;
stop)
    $SSHB sh -s < scripts/board/flight_control.sh && echo stopped
    ;;
status)
    $SSHB 'sh -s' <<'EOF'
echo "autostart: $([ -f /userdata/flight.enable ] && echo ON || echo off)"
echo "recorder:  $(ps | grep -q [f]light_run.sh && echo running || echo stopped), vo: $(pidof vo > /dev/null && echo running || echo stopped)"
echo "free:      $(df -m / | awk 'NR==2 {print $4}') MB"
last=$(ls -d /flights/[0-9][0-9][0-9]_* 2>/dev/null | tail -1)
if [ -n "$last" ]; then
    video="$last/video.h265"
    [ -f "$video" ] || video="$last/video.h264"
    n="?"
    if [ -f "$last/flight.bin" ]; then
        n=$(awk -F'[= ]' '/^flight_summary=/{print $2}' "$last/manifest.txt")
    elif [ -f "$last/frames.csv" ]; then
        n=$(($(wc -l < "$last/frames.csv") - 1))
    fi
    echo "last:      $last  video $(ls -l "$video" 2>/dev/null | awk '{printf "%.1f MB", $5/1048576}'), ${n:-?} frames"
    if [ -f "$last/vo.log.gz" ]; then gzip -dc "$last/vo.log.gz" | tail -1
    else tail -1 "$last/vo.log" 2>/dev/null; fi | cut -c1-160
fi
tail -4 /flights/flight_run.log 2>/dev/null
EOF
    ;;
list)
    $SSHB 'sh -s' <<'EOF'
for d in /flights/[0-9][0-9][0-9]_*; do
    [ -d "$d" ] || continue
    if [ -f "$d/flight.bin" ]; then
        set -- $(sed -n 's/^flight_summary=//p' "$d/manifest.txt")
        n=${1:-0}; ok=${2:-0}; dur=${3:-?}
    else
        n=$(($(wc -l < "$d/frames.csv" 2>/dev/null || echo 1) - 1))
        ok=$(awk -F, 'NR>1 && $4=="OK" {k++} END {print k+0}' "$d/frames.csv" 2>/dev/null)
        dur=$((n / 30))
    fi
    video="$d/video.h265"
    [ -f "$video" ] || video="$d/video.h264"
    sz=$(ls -l "$video" 2>/dev/null | awk '{printf "%.0f", $5/1048576}')
    echo "$(basename $d): $n frames ($dur s), OK $((n > 0 ? 100 * ok / n : 0)) %, video ${sz:-0} MB"
done
EOF
    ;;
get)
    if [[ -z "$2" ]]; then
        P="[0-9][0-9][0-9]_*"
    elif [[ $2 =~ ^$board_name_re$ ]]; then
        P="$2"
    elif [[ $2 =~ ^[0-9]{1,3}$ ]]; then
        P="$(printf '%03d' "$((10#$2))")_*"
    else
        echo "usage: $0 get [N|board_folder]"; exit 1
    fi
    d=$($SSHB "ls -d /flights/$P 2>/dev/null | tail -1")
    [[ $d =~ ^/flights/$board_name_re$ ]] || { echo "no such flight on the board"; exit 1; }
    mkdir -p video/flights || exit 1
    stage=$(mktemp -d video/flights/.download-XXXXXXXX) || exit 1
    trap 'rm -rf -- "$stage"' EXIT
    scp -q -r $SSH_OPTS "$H:$d" "$stage/" || exit 1
    board_name=${d##*/}
    stamp=$(date +%Y-%m-%d_%H-%M-%S) || exit 1
    base="video/flights/${stamp}__${board_name}"
    local_dir="$base"
    copy=1
    while :; do
        if [[ ! -e "$local_dir" && ! -L "$local_dir" ]]; then
            mv -nT -- "$stage/$board_name" "$local_dir" && [[ ! -d "$stage/$board_name" ]] && break
            # Другой процесс мог опубликовать копию между проверкой и mv.
            [[ -e "$local_dir" || -L "$local_dir" ]] || exit 1
        fi
        ((copy++))
        local_dir=$(printf '%s-%02d' "$base" "$copy")
    done
    echo "Downloaded to $local_dir"
    if [[ -f "$local_dir/flight.bin" ]]; then
        python3 tools/flight_unpack.py "$local_dir" || exit 1
    fi
    if [ -f "$local_dir/range.csv" ] || [ -f "$local_dir/range_uart.log" ]; then
        python3 tools/range_uart_report.py "$local_dir" || exit 1
    fi
    raw="$local_dir/video.h265"
    tag=(-tag:v hvc1)
    if [[ ! -f "$raw" ]]; then
        raw="$local_dir/video.h264"
        tag=()
    fi
    if [[ -f "$local_dir/video_index.csv" ]]; then
        ./scripts/build_guard.py -- cmake -S desktop -B desktop/build || exit $?
        ./scripts/build_guard.py -- cmake --build desktop/build --target flight_render || exit $?
        ./desktop/build/flight_render "$local_dir" --camera-only || exit 1
    elif [[ -f "$local_dir/flight.bin" ]]; then
        echo "Отсутствует индекс кадров в flight.bin. Копия сохранена в $local_dir." >&2
        exit 1
    else
        # Старые записи без индекса времени камеры.
        ffmpeg -hide_banner -loglevel error -y -r 30 -i "$raw" -c copy "${tag[@]}" "$local_dir/video.mp4" || exit 1
    fi

    echo "copied to $local_dir (video.mp4 to watch; run on the stand: ./desktop/build/vo_desktop $local_dir/video.mp4)"
    # отладочное видео «как в вебе»: сырое видео + снимки трекера (если плата их писала)
    if [ -f $local_dir/points.bin ] && [ -x desktop/build/flight_render ]; then
        ./desktop/build/flight_render "$local_dir" || exit 1
    elif [ -f $local_dir/points.bin ]; then
        echo "no desktop/build/flight_render: ./desktop/build.sh, then ./scripts/flight.sh render ${local_dir##*/}"
    fi
    if [[ -f "$local_dir/flight.bin" && -s "$local_dir/track.csv" && -s "$local_dir/gps_track.csv" ]] &&
       [[ $(head -n 3 "$local_dir/gps_track.csv" | wc -l) -ge 3 ]]; then
        py=tools/webui/.venv/bin/python
        [[ -x "$py" ]] || py=python3
        "$py" tools/track_compare.py "$local_dir" || echo "Сравнение GPS и VO не построено. Проверьте данные GPS и зависимости ПК." >&2
    fi
    ;;
render)
    if [[ $2 =~ ^$board_name_re$ || $2 =~ ^$download_name_re$ ]]; then
        local_dir="video/flights/$2"
    elif [[ $2 =~ ^[0-9]{1,3}$ ]]; then
        number=$(printf '%03d' "$((10#$2))")
        local_dir=""
        for dir in video/flights/"$number"_* video/flights/*__"${number}"_*; do
            [[ -d "$dir" ]] && local_dir="$dir"
        done
    else
        echo "usage: $0 render N|download_folder"; exit 1
    fi
    [[ -d "$local_dir" ]] || { echo "flight $2 is not downloaded"; exit 1; }
    if [[ -f "$local_dir/flight.bin" && ( ! -f "$local_dir/video_index.csv" || ! -f "$local_dir/frames.csv" || ! -f "$local_dir/points.bin" ) ]]; then
        python3 tools/flight_unpack.py "$local_dir" || exit 1
    fi
    [ -x desktop/build/flight_render ] || { echo "build it first: ./desktop/build.sh"; exit 1; }
    ./desktop/build/flight_render $local_dir
    ;;
rm)
    # что удалять: all — все полёты, N — полёт с номером N (только цифры — защита от чужих путей)
    case "$2" in
        all) P="[0-9][0-9][0-9]_*" ;;
        ''|*[!0-9]*) echo "usage: $0 rm N|all"; exit 1 ;;
        *) P="$(printf %03d $((10#$2)))_*" ;;
    esac
    # папку, в которую vo пишет сейчас (последняя, если vo работает), не трогаем
    $SSHB "busy=''; pidof vo > /dev/null && busy=\$(ls -d /flights/[0-9][0-9][0-9]_* 2>/dev/null | tail -1); n=0
for d in /flights/$P; do
    [ -d \"\$d\" ] || continue
    if [ \"\$d\" = \"\$busy\" ]; then echo \"kept \$d (recording now)\"; continue; fi
    rm -rf \"\$d\" && echo \"deleted \$d\" && n=\$((n+1))
done
sync; echo \"\$n deleted, free \$(df -m / | awk 'NR==2 {print \$4}') MB\""
    ;;
*)
    sed -n '2,14p' "$0"
    exit 1
    ;;
esac
