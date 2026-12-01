#!/bin/sh
# @file flight_ir_cut.sh
# @brief Сохранить -ir-cut на плате и задать режим работающей камеры VEYE через I²C.
set -eu
case "${1:-}" in
    1) mode=0xff ;;
    0) mode=0xfe ;;
    *) exit 2 ;;
esac
cfg=/userdata/vo.cfg
if [ -e /sys/bus/i2c/drivers/imx290/4-001a ] ||
   [ "$(awk '$1 ~ /^--?camera$/ {v=$2} END {print v}' "$cfg")" = imx290 ]; then
    echo unsupported
    exit 2
fi
tmp=$(mktemp "${cfg}.XXXXXX")
trap 'rm -f "$tmp"' EXIT
# Последний ключ имеет приоритет над параметрами камеры в старых конфигурациях.
awk -v mode="$1" '
    $1 ~ /^--?color$/ { configured=0 }
    $1 ~ /^--?ir-cut$/ {
        sub(/ir-cut[[:space:]]+[^[:space:]#]+/, "ir-cut " mode)
        configured=1
    }
    { print }
    END { if (!configured) print "-ir-cut " mode }
' "$cfg" > "$tmp"
if ! cmp -s "$tmp" "$cfg"; then
    mv "$tmp" "$cfg"
    sync
fi
echo saved
if pidof vo >/dev/null; then
    value=$(i2ctransfer -f -y 4 w2@0x3b 0x00 0x02 r1)
    if [ "$value" != "$mode" ]; then
        i2ctransfer -f -y 4 w3@0x3b 0x00 0x02 "$mode"
        value=$(i2ctransfer -f -y 4 w2@0x3b 0x00 0x02 r1)
    fi
    [ "$value" = "$mode" ] || exit 1
    echo applied
fi
