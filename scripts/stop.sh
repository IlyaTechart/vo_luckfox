#!/bin/bash
# Stop gdbserver and the program on the board.
source "$(dirname "$0")/common.sh"
ssh $SSH_OPTS "$BOARD" "killall -q gdbserver; true" &&
ssh $SSH_OPTS "$BOARD" sh -s < "$PROJECT_DIR/scripts/board/flight_control.sh"
