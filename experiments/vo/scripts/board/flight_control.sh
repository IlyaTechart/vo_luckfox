#!/bin/sh
# start/stop управляют текущим сеансом, on/off также меняют автозапуск при включении питания.
# Тот же файл можно передать старой установке платы через ssh HOST sh -s.
# Упорядочиваем одновременные команды из init, CLI и веб-интерфейса.
exec 8>/run/vo-control.lock || exit 1
flock -n 8 || { echo "Другая команда уже переключает режим записи. Дождитесь её завершения." >&2; exit 1; }
case "${1:-stop}" in
    on|start)
        [ -x /userdata/flight_run.sh ] || { echo "flight recorder is not installed" >&2; exit 1; }
        if [ "$1" = on ]; then
            touch /userdata/flight.enable && sync || exit 1
        fi
        rm -f /tmp/flight.stop || exit 1
        if ! flock -n /run/vo-flight.lock true; then echo "already running"; exit 0; fi
        /userdata/flight_run.sh </dev/null >/dev/null 2>&1 8>&- &
        # Удерживаем блокировку управления, пока новый процесс не захватил блокировку записи.
        runner=$!
        i=0
        while kill -0 "$runner" 2>/dev/null && [ "$i" -lt 25 ]; do
            # Проверяем дескриптор дочернего процесса. Пробный flock здесь мог занять
            # блокировку ровно в момент старта, и flight_run.sh сразу завершался.
            if grep -q '^lock:.*FLOCK.*WRITE' "/proc/$runner/fdinfo/9" 2>/dev/null; then
                echo started; exit 0
            fi
            sleep 0.2
            i=$((i + 1))
        done
        echo "flight recorder failed to start; see /flights/flight_run.log" >&2
        exit 1
        ;;
    off) rm -f /userdata/flight.enable && sync || exit 1 ;;
    stop) ;;
    *) echo "usage: flight_control.sh on|off|start|stop" >&2; exit 2 ;;
esac
touch /tmp/flight.stop || exit 1
signalled=
i=0
while [ "$i" -lt 75 ]; do
    pids=$(pidof vo 2>/dev/null)
    if [ -n "$pids" ]; then
        if [ "$pids" != "$signalled" ]; then
            kill -TERM $pids 2>/dev/null
            signalled=$pids
        fi
    elif flock -n /run/vo-flight.lock true && flock -n /run/vo-session.lock true; then
        exit 0
    fi
    sleep 0.2
    i=$((i + 1))
done
echo "vo: timed out waiting for recording to close" >&2
exit 1
