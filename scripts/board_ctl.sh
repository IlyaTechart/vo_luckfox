#!/usr/bin/env bash
# Менеджер подключения и тестовых запусков на плате RV1106 (Luckfox Pico Ultra W / Pico Zero).
# Использование:
#   ./scripts/board_ctl.sh host          — вывести доступный SSH-алиас платы
#   ./scripts/board_ctl.sh ip            — вывести IP-адрес выбранного алиаса
#   ./scripts/board_ctl.sh status        — сводка по плате, памяти, RGA/RVE и процессам
#   ./scripts/board_ctl.sh ensure-idle   — остановить стендовые процессы (не трогая запись полёта)
#   ./scripts/board_ctl.sh deploy-replay — собрать Release и залить vo_replay в /userdata/bench/

set -euo pipefail

PROJECT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SSH_COMMON="-o BatchMode=yes -o ConnectTimeout=3"

resolve_host() {
    if [[ -n "${BOARD_HOST:-}" ]]; then
        echo "$BOARD_HOST"
        return 0
    fi
    local candidate
    for candidate in luckfox-ultra-w luckfox-usb luckfox luckfox-router; do
        if ssh $SSH_COMMON "$candidate" "true" >/dev/null 2>&1; then
            echo "$candidate"
            return 0
        fi
    done
    echo "Ошибка: ни один SSH-хост платы (luckfox-ultra-w, luckfox-usb, luckfox, luckfox-router) не отвечает." >&2
    return 1
}

resolve_ip() {
    local host
    host=$(resolve_host)
    ssh -G "$host" | awk '$1 == "hostname" { print $2; exit }'
}

# На некоторых прошивках ps по SSH выводит только короткое имя процесса.
# Читаем аргументы через /proc и проверяем отдельный ключ -rec без обрезки строки.
vo_scan='
    scan_vo() {
        [ -r /proc/self/comm ] || return 1
        for dir in /proc/[0-9]*; do
            read -r name 2>/dev/null < "$dir/comm" || continue
            case "$name" in
                vo|vo_phase|vo_klt|vo_ccorr|vo_replay|vo_synth|flight_research) ;;
                *) continue ;;
            esac
            args=$(tr "\000" "\n" < "$dir/cmdline") || return 1
            [ -n "$args" ] || continue
            role=live
            case "$name" in vo_replay|vo_synth|flight_research) role=test ;; esac
            if printf "%s\n" "$args" | grep -qx -e "-rec"; then role=recording; fi
            printf "%s %s %s\n" "${dir##*/}" "$name" "$role"
        done
    }
    active=$(scan_vo) || { echo "Ошибка чтения процессов платы" >&2; exit 2; }
'

cmd=${1:-status}

case "$cmd" in
    host)
        resolve_host
        ;;
    ip)
        resolve_ip
        ;;
    status)
        host=$(resolve_host)
        ip=$(ssh -G "$host" | awk '$1 == "hostname" { print $2; exit }')
        echo "SSH host: $host ($ip)"
        ssh $SSH_COMMON "$host" "$vo_scan"'
            printf "DT model: "
            tr -d "\000" </proc/device-tree/model 2>/dev/null || printf "unknown"
            echo
            uname -a
            grep -E "MemTotal|MemAvailable" /proc/meminfo
            df -h /userdata /tmp 2>/dev/null || df -h
            ls -l /dev/rga /dev/rve 2>/dev/null || true
            echo "Active VO/test processes:"
            echo "${active:-  (none)}"
        '
        ;;
    ensure-idle)
        host=$(resolve_host)
        ssh $SSH_COMMON "$host" "$vo_scan"'
            if echo "$active" | grep -q " recording$" || ! flock -n /run/vo-flight.lock true; then
                echo "Запись заняла плату. Выполните на плате /userdata/flight_control.sh stop перед ensure-idle и start после работы." >&2
                exit 2
            fi
            if [ -n "$active" ]; then
                echo "$active" | while read -r pid name role; do
                    # Сигнал адресован только найденному процессу с тем же именем.
                    [ "$(cat /proc/$pid/comm 2>/dev/null)" = "$name" ] || continue
                    if [ "$role" = test ]; then kill -TERM "$pid"; else kill -INT "$pid"; fi
                done
                sleep 1
            fi
            active=$(scan_vo) || exit 2
            if [ -n "$active" ]; then
                echo "Плата занята: $active" >&2
                exit 2
            fi
        '
        echo "Board $host is idle and ready for exclusive single-process test."
        ;;
    deploy-replay)
        host=$(resolve_host)
        BUILD_TYPE=Release "$PROJECT_DIR/scripts/build.sh"
        BOARD_HOST="$host" "$0" ensure-idle
        ssh $SSH_COMMON "$host" "mkdir -p /userdata/bench"
        scp $SSH_COMMON "$PROJECT_DIR/build/vo_replay" "$host:/userdata/bench/vo_replay"
        local_sha=$(sha256sum "$PROJECT_DIR/build/vo_replay" | awk '{print $1}')
        remote_sha=$(ssh $SSH_COMMON "$host" "sha256sum /userdata/bench/vo_replay" | awk '{print $1}')
        if [[ "$local_sha" != "$remote_sha" ]]; then
            echo "Ошибка: контрольная сумма vo_replay на плате не совпала!" >&2
            exit 1
        fi
        echo "Deployed vo_replay to $host:/userdata/bench/vo_replay (sha256: ${remote_sha:0:16}...)"
        ;;
    *)
        echo "Неизвестная команда: $cmd (ожидается: host | ip | status | ensure-idle | deploy-replay)" >&2
        exit 2
        ;;
esac
