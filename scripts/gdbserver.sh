#!/bin/bash
# 4) Start gdbserver on the board; VS Code (F5) connects to it.
source "$(dirname "$0")/common.sh"
ssh $SSH_OPTS $BOARD "killall -q gdbserver $APP; cd $REMOTE_DIR && gdbserver :$GDB_PORT ./$APP $*"
