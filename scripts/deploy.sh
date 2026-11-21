#!/bin/bash
# 2) Deploy: copy the executable and its settings file vo.cfg to the board (/userdata).
set -e
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
[ -f build/$APP ] || { echo "build/$APP not found, build the project first"; exit 1; }
# a running copy would make the file busy: stop it and wait until it has exited
ssh $SSH_OPTS $BOARD "killall -q gdbserver $APP; for i in 1 2 3 4 5 6 7 8 9 10; do pidof $APP >/dev/null || break; sleep 0.3; done; true"
scp $SSH_OPTS build/$APP $BOARD:$REMOTE_DIR/$APP
scp $SSH_OPTS build/m01_test $BOARD:$REMOTE_DIR/m01_test
scp $SSH_OPTS $APP.cfg $BOARD:$REMOTE_DIR/$APP.cfg
echo "deployed: $BOARD:$REMOTE_DIR/$APP (+ $APP.cfg)"
