#!/bin/bash
# 2) Deploy: copy the executable and its settings file vo.cfg to the board (/userdata).
set -e
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
[ -f build/$APP ] || { echo "build/$APP not found, build the project first"; exit 1; }
# a running copy would make the file busy: stop it and wait until it has exited
host=${1:-$BOARD}
ssh $SSH_OPTS "$host" "killall -q gdbserver; true"
ssh $SSH_OPTS "$host" sh -s < "$PROJECT_DIR/scripts/board/flight_control.sh"
"$PROJECT_DIR/scripts/send_services.sh" "$host"
scp $SSH_OPTS build/$APP $host:$REMOTE_DIR/$APP
scp $SSH_OPTS build/m01_test build/mav_test $host:$REMOTE_DIR/
scp $SSH_OPTS $APP.cfg $host:$REMOTE_DIR/$APP.cfg
echo "deployed: $host:$REMOTE_DIR/$APP (+ $APP.cfg)"
