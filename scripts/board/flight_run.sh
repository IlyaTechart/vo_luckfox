#!/bin/sh
# flight_run.sh — АВТОНОМНАЯ запись полёта на плате (кладётся в /userdata, запускает /etc/init.d/S99vo_flight
# при включении питания, если есть файл /userdata/flight.enable).
#
#   1. ждёт DELAY (30) секунд (камера и система просыпаются) — светодиод мигает ЧАСТО;
#   2. создаёт папку /flights/NNN_ММДД_ЧЧММ и запускает /userdata/vo -rec ПАПКА:
#      video.h264 (сырое видео 1920×1080), frames.csv (журнал по кадрам), vo.log (сообщения vo);
#   3. пока идёт запись и video.h264 растёт — светодиод мигает РЕДКО (раз в секунду);
#      файл не растёт > 5 с или места < MIN_FREE_MB — светодиод ГОРИТ (ошибка), запись не прерывается;
#   4. vo вышла сама (сбой) — через 2 с новый запуск в новую папку (не больше MAX_RESTARTS раз),
#      потом светодиод горит постоянно.
# Остановить: touch /tmp/flight.stop; killall -INT vo  (так делают scripts/flight.sh off и S99vo_flight stop).
# Питание можно просто выключить: журнал и видео сбрасываются на диск раз в секунду.

DIR=/flights            # куда писать (корневой раздел eMMC, ~5 ГБ свободно)
VO=/userdata/vo
LED=/sys/class/leds/work
DELAY=30                # задержка после включения, с
MIN_FREE_MB=300         # меньше свободного места — не начинать (и ошибка на светодиоде)
MAX_RESTARTS=5          # сколько раз перезапускать упавшую vo

led_mode_manual() { echo none > $LED/trigger 2>/dev/null; }
led() { echo "$1" > $LED/brightness 2>/dev/null; }
free_mb() { df -m / | awk 'NR==2 {print $4}'; }
log() { echo "$(date '+%H:%M:%S') $*" >> $DIR/flight_run.log; }

mkdir -p $DIR
rm -f /tmp/flight.stop
led_mode_manual
log "start (delay $DELAY s)"

# 1. Ждём, мигая часто.
i=0
while [ $i -lt $((DELAY * 5)) ]; do
    led 1; usleep 100000; led 0; usleep 100000
    i=$((i + 1))
    [ -f /tmp/flight.stop ] && { log "stopped while waiting"; exit 0; }
done

restarts=0
while :; do
    if [ "$(free_mb)" -lt $MIN_FREE_MB ]; then
        log "no space: $(free_mb) MB free"
        led 1
        exit 1
    fi
    # Камера занята другой vo (запуск из веб-интерфейса «Запустить с видео») — ждём, пока она закончит,
    # а не стартуем впустую: иначе каждая попытка — пустая папка полёта и в конце «too many restarts».
    if pidof vo > /dev/null; then
        log "camera busy (another vo is running), waiting"
        while pidof vo > /dev/null; do
            led 1; sleep 1; led 0; sleep 1               # медленное мигание 1 раз в 2 с — ждём камеру
            [ -f /tmp/flight.stop ] && { log "stopped while waiting for camera"; exit 0; }
        done
        log "camera free"
        sleep 2
    fi
    # номер = наибольший существующий + 1 (не «число папок + 1»: после удаления старых номера бы повторились)
    last=$(ls -d $DIR/[0-9][0-9][0-9]_* 2>/dev/null | tail -1)
    n=$(basename "${last:-000_}" | cut -c1-3 | sed 's/^0*//')
    d=$DIR/$(printf %03d $((${n:-0} + 1)))_$(date +%m%d_%H%M)
    mkdir -p $d
    log "vo -> $d"
    cd /userdata
    $VO -rec $d > $d/vo.log 2>&1 &
    pid=$!

    # 3. Пока vo жива: светодиод мигает раз в секунду, если видео растёт.
    last=0; still=0; on=0
    while kill -0 $pid 2>/dev/null; do
        size=$(ls -l $d/video.h264 2>/dev/null | awk '{print $5}')
        size=${size:-0}
        if [ "$size" -gt "$last" ]; then still=0; else still=$((still + 1)); fi
        last=$size
        if [ $still -gt 5 ] || [ "$(free_mb)" -lt $MIN_FREE_MB ]; then
            led 1                                   # ошибка: видео не пишется / кончается место
        else
            on=$((1 - on)); led $on                 # всё хорошо: мигаем
        fi
        sleep 1
    done
    wait $pid
    rc=$?
    log "vo exited, code $rc"
    [ -f /tmp/flight.stop ] && { log "stopped"; led 0; exit 0; }
    restarts=$((restarts + 1))
    if [ $restarts -gt $MAX_RESTARTS ]; then
        log "too many restarts"
        led 1
        exit 1
    fi
    sleep 2
done
