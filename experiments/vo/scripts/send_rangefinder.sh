#!/bin/bash
# Отдельная установка дальномера для стендовой диагностики.
exec "$(dirname "$0")/send_services.sh" "${1:-}" rangefinder
