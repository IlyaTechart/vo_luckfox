#!/bin/bash
# 13) Flight recording on the board (autonomous, no laptop in the air). Board side: scripts/board/flight_run.sh.
#     Usage: ./scripts/flight.sh install   — copy vo, mav_test, vo.cfg, flight_run.sh and the autostart script to the board
#            ./scripts/flight.sh on        — record automatically on every power-on (creates /userdata/flight.enable)
#            ./scripts/flight.sh off       — no autostart; also stops a recording that is running now
#            ./scripts/flight.sh start     — start recording now (once Linux uptime reaches 10 s) — for a test
#            ./scripts/flight.sh stop      — stop the recording now
#            ./scripts/flight.sh status    — autostart on/off, running or not, free space, last flight, log
#            ./scripts/flight.sh list      — flights on the board: duration, OK %, size
#            ./scripts/flight.sh get [N]   — copy flight N (default: last) to video/flights/ and make an .mp4 to watch
#            ./scripts/flight.sh rm N|all  — delete flight N (or all) on the board; the one being recorded now is kept
#            ./scripts/flight.sh render N  — (re)build video_debug.mp4 of a downloaded flight (points.bin + video.h264)
#     Board: USB (luckfox-usb) if reachable, else Wi-Fi.
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
if ping -c 1 -W 1 172.32.0.93 > /dev/null 2>&1; then H=luckfox-usb; else H=$BOARD; fi
SSHB="ssh $SSH_OPTS $H"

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
    $SSHB "touch /userdata/flight.enable; sync" && echo "autostart ON: recording starts once Linux uptime reaches 10 s"
    ;;
off)
    $SSHB "rm -f /userdata/flight.enable && sync" &&
    $SSHB sh -s < scripts/board/flight_control.sh && echo "autostart OFF, recording stopped"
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
    echo "last:      $last  video $(ls -l $last/video.h264 2>/dev/null | awk '{printf "%.1f MB", $5/1048576}'), $(($(wc -l < $last/frames.csv) - 1)) frames"
    tail -1 $last/vo.log 2>/dev/null | cut -c1-160
fi
tail -4 /flights/flight_run.log 2>/dev/null
EOF
    ;;
list)
    $SSHB 'sh -s' <<'EOF'
for d in /flights/[0-9][0-9][0-9]_*; do
    [ -d "$d" ] || continue
    n=$(($(wc -l < $d/frames.csv 2>/dev/null || echo 1) - 1))
    ok=$(awk -F, 'NR>1 && $4=="OK" {k++} END {print k+0}' $d/frames.csv 2>/dev/null)
    sz=$(ls -l $d/video.h264 2>/dev/null | awk '{printf "%.0f", $5/1048576}')
    echo "$(basename $d): $n frames ($((n / 30)) s), OK $((n > 0 ? 100 * ok / n : 0)) %, video ${sz:-0} MB"
done
EOF
    ;;
get)
    if [ -n "$2" ]; then P="$(printf %03d $2)_*"; else P="[0-9][0-9][0-9]_*"; fi
    d=$($SSHB "ls -d /flights/$P 2>/dev/null | tail -1")
    [ -n "$d" ] || { echo "no such flight on the board"; exit 1; }
    mkdir -p video/flights
    scp -q -r $SSH_OPTS $H:$d video/flights/ || exit 1
    local_dir=video/flights/$(basename $d)
    if [ -f "$local_dir/range.csv" ] || [ -f "$local_dir/range_uart.log" ]; then
        python3 tools/range_uart_report.py "$local_dir" || exit 1
    fi
    ffmpeg -hide_banner -loglevel error -y -r 30 -i $local_dir/video.h264 -c copy $local_dir/video.mp4 &&
        echo "copied to $local_dir (video.mp4 to watch; run on the stand: ./desktop/build/vo_desktop $local_dir/video.mp4)"
    # отладочное видео «как в вебе»: сырое видео + снимки трекера (если плата их писала)
    if [ -f $local_dir/points.bin ] && [ -x desktop/build/flight_render ]; then
        ./desktop/build/flight_render $local_dir
    elif [ -f $local_dir/points.bin ]; then
        echo "no desktop/build/flight_render: ./desktop/build.sh, then ./scripts/flight.sh render $(basename $d | cut -c1-3)"
    fi
    ;;
render)
    case "$2" in ''|*[!0-9]*) echo "usage: $0 render N"; exit 1 ;; esac
    local_dir=$(ls -d video/flights/$(printf %03d $((10#$2)))_* 2>/dev/null | tail -1)
    [ -n "$local_dir" ] || { echo "flight $2 is not downloaded (./scripts/flight.sh get $2)"; exit 1; }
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
