#!/bin/bash
# 5) Clean: remove build output (and the copy on the board with --board).
source "$(dirname "$0")/common.sh"
cd "$PROJECT_DIR"
rm -rf build
echo "removed build/"
if [ "$1" = "--board" ]; then
    ssh $SSH_OPTS $BOARD "killall -q gdbserver $APP; rm -f $REMOTE_DIR/$APP" && echo "removed $BOARD:$REMOTE_DIR/$APP"
fi
