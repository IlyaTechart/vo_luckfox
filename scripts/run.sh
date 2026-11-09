#!/bin/bash
# 3) Run the executable on the board (Ctrl+C stops it).
source "$(dirname "$0")/common.sh"
ssh -t $SSH_OPTS $BOARD "cd $REMOTE_DIR && ./$APP $*"
