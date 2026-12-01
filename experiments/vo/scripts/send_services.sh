#!/bin/bash
# Атомарно устанавливает оба процесса датчиков рядом с vo.
set -e
source "$(dirname "$0")/common.sh"
services=(rangefinder flight_controller)
if [[ ${2:-} == rangefinder ]]; then services=(rangefinder); fi
for service in "${services[@]}"; do
    ssh $SSH_OPTS "${1:-$BOARD}" "service=$service"'
    set -e
    tmp=$(mktemp /userdata/$service.XXXXXX)
    trap '\''rm -f "$tmp"'\'' EXIT
    cat > "$tmp"
    chmod 755 "$tmp"
    mv "$tmp" /userdata/$service' < "$PROJECT_DIR/build/$service"
done
