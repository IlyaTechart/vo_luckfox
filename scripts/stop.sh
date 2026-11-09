#!/bin/bash
# Stop gdbserver and the program on the board.
source "$(dirname "$0")/common.sh"
ssh $SSH_OPTS $BOARD "killall -q gdbserver $APP; true"
