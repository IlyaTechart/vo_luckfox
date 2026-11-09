#!/bin/bash
# 9) Send only the settings file vo.cfg to the board (/userdata/vo.cfg), without the program.
#    Edit vo.cfg on the PC (VS Code shows Russian comments; nano on the board cannot), then run this.
#    vo reads the file at start, so restart vo afterwards. stream.sh and deploy.sh send it as well.
source "$(dirname "$0")/common.sh"
scp -q $SSH_OPTS "$PROJECT_DIR/$APP.cfg" $BOARD:$REMOTE_DIR/$APP.cfg || exit 1
echo "sent: $APP.cfg -> $BOARD:$REMOTE_DIR/$APP.cfg"
# show the settings lines without comments: what vo will take
grep -v '^\s*#' "$PROJECT_DIR/$APP.cfg" | sed 's/\s*#.*//' | grep -v '^\s*$' | tr '\n' ' '; echo
