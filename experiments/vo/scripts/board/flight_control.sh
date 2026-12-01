#!/bin/sh
# Запускает или завершает текущий сеанс. flight.enable сохраняется для следующего включения платы.
# Тот же файл можно передать старой установке платы через ssh HOST sh -s.
# Упорядочиваем одновременные команды из init, CLI и веб-интерфейса.
exec 8>/run/vo-control.lock || exit 1
flock 8 || exit 1
case "${1:-stop}" in
    start)
        [ -x /userdata/flight_run.sh ] || { echo "flight recorder is not installed" >&2; exit 1; }
        rm -f /tmp/flight.stop || exit 1
        if ! flock -n /run/vo-flight.lock true; then echo "already running"; exit 0; fi
        /userdata/flight_run.sh </dev/null >/dev/null 2>&1 8>&- &
        echo started
        exit 0
        ;;
    stop) ;;
    *) echo "usage: flight_control.sh start|stop" >&2; exit 2 ;;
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
