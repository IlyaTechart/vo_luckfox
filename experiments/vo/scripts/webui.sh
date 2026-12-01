#!/bin/bash
# 0) Web interface: board (build, deploy, run, debug video in the browser) and vo.cfg settings.
#    Starts the server (tools/webui/app.py) and opens http://localhost:8080 in the Windows browser.
#    The first start creates tools/webui/.venv and installs Flask there (no sudo needed).
#    Stop: Ctrl+C in this terminal.
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR/tools/webui"
if [ ! -x .venv/bin/python ]; then
    echo "creating tools/webui/.venv with Flask..."
    python3 -m venv .venv || exit 1
fi
if ! .venv/bin/python -c 'import flask, markdown, numpy, cv2' 2>/dev/null; then
    .venv/bin/pip install -q flask markdown numpy 'opencv-python-headless>=4.8,<5' || exit 1
fi
PORT=${WEBUI_PORT:-8080}
( sleep 1.5; cmd.exe /c start "" "http://localhost:$PORT" >/dev/null 2>&1 ) &
exec .venv/bin/python app.py
