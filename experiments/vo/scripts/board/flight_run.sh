#!/bin/sh
# flight_run.sh — АВТОНОМНАЯ запись полёта на плате (кладётся в /userdata, запускает /etc/init.d/S99vo_flight
# при включении питания, если есть файл /userdata/flight.enable).
#
#   1. ждёт до DELAY секунд работы Linux (камера и система просыпаются) — светодиод мигает ЧАСТО;
#   2. создаёт папку /flights/NNN_ММДД_ЧЧММ и запускает /userdata/vo -rec ПАПКА:
#      video.h265 (сырое видео 1920×1080), flight.bin (журналы), vo.log (диагностика запуска);
#   3. пока идёт запись и video.h265 растёт — светодиод мигает РЕДКО (раз в секунду);
#      файл не растёт > 5 с или места < MIN_FREE_MB — светодиод ГОРИТ (ошибка), запись не прерывается;
#   4. vo вышла сама (сбой) — через 2 с новый запуск в новую папку (не больше MAX_RESTARTS раз),
#      потом светодиод горит постоянно.
# Остановить: touch /tmp/flight.stop; killall -INT vo  (так делают scripts/flight.sh off и S99vo_flight stop).
# Перед выключением желательно остановить запись: периодический fsync не гарантирует целостность при обрыве.

DIR=/flights            # куда писать (корневой раздел eMMC, ~5 ГБ свободно)
VO=/userdata/vo
LED=/sys/class/leds/work
DELAY=10                # задержка после включения, с
MIN_FREE_MB=300         # меньше свободного места — не начинать (и ошибка на светодиоде)
MAX_RESTARTS=5          # сколько раз перезапускать упавшую vo

led_mode_manual() { echo none > $LED/trigger 2>/dev/null; }
led() { echo "$1" > $LED/brightness 2>/dev/null; }
session_busy() { pidof vo >/dev/null || ! flock -n /run/vo-session.lock true; }
free_mb() { df -m / | awk 'NR==2 {print $4}'; }
log() { echo "$(date '+%H:%M:%S') $*" >> $DIR/flight_run.log; }

# flock освобождается при завершении процесса и не оставляет устаревшую блокировку после перезагрузки.
exec 9>/run/vo-flight.lock
flock -n 9 || exit 0
mkdir -p $DIR
[ -f /tmp/flight.stop ] && exit 0
led_mode_manual
log "start (record at boot uptime $DELAY s)"

# 1. Считаем от загрузки ядра, чтобы время init-скриптов входило в задержку.
while :; do
    read up rest < /proc/uptime
    [ "${up%%.*}" -ge "$DELAY" ] && break
    led 1; usleep 100000; led 0; usleep 100000
    [ -f /tmp/flight.stop ] && { log "stopped while waiting"; exit 0; }
done
[ -f /tmp/flight.stop ] && { log "stopped before recording"; exit 0; }

restarts=0
while :; do
    [ -f /tmp/flight.stop ] && { log "stopped"; led 0; exit 0; }
    if [ "$(free_mb)" -lt $MIN_FREE_MB ]; then
        log "no space: $(free_mb) MB free"
        led 1
        exit 1
    fi
    # Камера занята другой vo (запуск из веб-интерфейса «Запустить с видео») — ждём, пока она закончит,
    # а не стартуем впустую: иначе каждая попытка — пустая папка полёта и в конце «too many restarts».
    if session_busy; then
        log "camera busy (another vo is running), waiting"
        while session_busy; do
            led 1; sleep 1; led 0; sleep 1               # медленное мигание 1 раз в 2 с — ждём камеру
            [ -f /tmp/flight.stop ] && { log "stopped while waiting for camera"; exit 0; }
        done
        log "camera free"
        sleep 2
    fi
    [ -f /tmp/flight.stop ] && { led 0; exit 0; }
    # номер = наибольший существующий + 1 (не «число папок + 1»: после удаления старых номера бы повторились)
    last=$(ls -d $DIR/[0-9][0-9][0-9]_* 2>/dev/null | tail -1)
    n=$(basename "${last:-000_}" | cut -c1-3 | sed 's/^0*//')
    d=$DIR/$(printf %03d $((${n:-0} + 1)))_$(date +%m%d_%H%M)
    mkdir "$d" || exit 1
    cp /userdata/vo.cfg "$d/vo.cfg" || exit 1
    {
        echo "schema=2"
        echo "boot_id=$(cat /proc/sys/kernel/random/boot_id)"
        echo "launch_uptime_s=$(cut -d' ' -f1 /proc/uptime)"
        echo "clock=V4L2_MONOTONIC_plus_MAVLink_TIMESYNC"
        echo "video_codec=hevc"
        echo "video_mapping=video_index.csv"
        sha256sum "$VO" /userdata/vo_phase /userdata/vo_klt /userdata/vo_ccorr /userdata/flight_controller /userdata/rangefinder "$d/vo.cfg"
    } > "$d/manifest.txt"
    log "vo -> $d"
    cd /userdata
    "$VO" "$d/vo.cfg" -rec "$d" > "$d/vo.log" 2>&1 9>&- &
    pid=$!

    # 3. Пока vo жива: светодиод мигает раз в секунду, если видео растёт.
    last=0; still=0; on=0; disk_full=0
    while kill -0 "$pid" 2>/dev/null; do
        if [ -f /tmp/flight.stop ]; then
            kill -TERM "$pid" 2>/dev/null
            break
        fi
        size=$(ls -l $d/video.h265 2>/dev/null | awk '{print $5}')
        size=${size:-0}
        if [ "$size" -gt "$last" ]; then still=0; else still=$((still + 1)); fi
        last=$size
        if [ "$(free_mb)" -lt $MIN_FREE_MB ]; then
            log "low space: stopping recording cleanly"
            disk_full=1
            kill -INT "$pid"
            break
        fi
        if [ $still -gt 5 ]; then
            led 1                                   # ошибка: видео не пишется / кончается место
        else
            on=$((1 - on)); led $on                 # всё хорошо: мигаем
        fi
        sleep 1
    done
    wait $pid
    rc=$?
    {
        echo "vo_exit_code=$rc"
        echo "end_uptime_s=$(cut -d' ' -f1 /proc/uptime)"
    } >> "$d/manifest.txt"
    if [ -f "$d/flight.bin" ]; then
        echo "logs=flight.bin" >> "$d/manifest.txt"
        grep '^flight_summary=' "$d/vo.log" >> "$d/manifest.txt"
        # Аварийная консоль доступна с первых секунд, даже если VO не запустился.
        if [ "$rc" = 0 ]; then
            gzip "$d/vo.log" || log "console left uncompressed"
        fi
    fi
    log "vo exited, code $rc"
    [ "$disk_full" -eq 1 ] && { led 1; exit 1; }
    [ -f /tmp/flight.stop ] && { log "stopped"; led 0; exit 0; }
    restarts=$((restarts + 1))
    if [ $restarts -gt $MAX_RESTARTS ]; then
        log "too many restarts"
        led 1
        exit 1
    fi
    sleep 2
done
