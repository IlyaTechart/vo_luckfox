#!/bin/sh
# @file wifi_ap.sh
# @brief Автономная точка Wi-Fi платы. Конфиг с паролем существует только на плате.
# Запуск: /userdata/wifi_ap.sh start|stop|status. USB-сеть не меняется.

CONF=/userdata/wifi-ap/hostapd.conf
DHCP=/userdata/wifi-ap/dnsmasq.conf
AP_PID=/run/vo-hostapd.pid
DHCP_PID=/run/vo-dnsmasq.pid
START_PID=/run/vo-ap-start.pid
AP_IP=192.168.50.1

# @brief Остановить только принадлежащий этой службе процесс по PID-файлу.
stop_pid() {
    if [ -f "$1" ]; then
        pid=$(cat "$1")
        case "$pid" in ''|*[!0-9]*) return 1;; esac
        kill "$pid" 2>/dev/null || true
        rm -f "$1"
    fi
}

# @brief Поднять AP после появления драйвера; прежний клиент Wi-Fi должен освободить wlan0.
run_ap() {
    i=0
    while [ ! -e /sys/class/net/wlan0 ]; do
        i=$((i+1)); [ "$i" -ge 60 ] && { echo 'wlan0 unavailable'; return 1; }
        sleep 1
    done
    # Служба SDK может заново запускать клиент; останавливаем её, а не USB или запись полёта.
    killall -q rkwifi_server 2>/dev/null || true
    for name in wpa_supplicant udhcpc; do
        for pid in $(pidof "$name"); do
            args=$(tr '\000' ' ' < /proc/$pid/cmdline)
            case "$args" in *wlan0*) kill "$pid" 2>/dev/null || true;; esac
        done
    done
    dhcpcd -k wlan0 2>/dev/null || true
    sleep 1
    ip link set wlan0 down || return 1
    ip addr flush dev wlan0
    ip addr add "$AP_IP/24" dev wlan0 || return 1
    ip link set wlan0 up || return 1
    hostapd -B -P "$AP_PID" -f /tmp/vo-hostapd.log "$CONF" || return 1
    if ! dnsmasq --conf-file="$DHCP" --pid-file="$DHCP_PID"; then
        stop_pid "$AP_PID"
        return 1
    fi
    echo "Luckfox-VO ready at $AP_IP"
}

case "$1" in
start)
    [ -r "$CONF" ] && [ -r "$DHCP" ] || { echo 'AP configuration missing'; exit 1; }
    if [ -r "$AP_PID" ] && kill -0 "$(cat "$AP_PID")" 2>/dev/null; then exit 0; fi
    if [ -r "$START_PID" ] && kill -0 "$(cat "$START_PID")" 2>/dev/null; then exit 0; fi
    "$0" run > /tmp/vo-wifi-ap.log 2>&1 &
    echo $! > "$START_PID"
    ;;
run)
    run_ap
    code=$?
    rm -f /run/vo-ap-start.pid
    exit "$code"
    ;;
stop)
    stop_pid "$START_PID"
    stop_pid "$DHCP_PID"
    stop_pid "$AP_PID"
    ;;
status)
    ip -4 addr show wlan0
    iw dev wlan0 info
    for file in "$AP_PID" "$DHCP_PID"; do
        if [ -r "$file" ] && kill -0 "$(cat "$file")" 2>/dev/null; then
            echo "$file: running"
        else echo "$file: stopped"; fi
    done
    ;;
*) echo "Usage: $0 start|stop|status"; exit 1;;
esac
