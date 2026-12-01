#!/bin/bash
# 12) PC test stand with the tracker ON THE BOARD, over the USB network (real time, frames not compressed).
#     The PC (vo_desktop) draws the synthetic flight and shows its usual windows (frame with points, path,
#     summary, logs in desktop/logs); every frame goes to the board (vo_synth --listen), which puts it straight
#     into an RVE slot, runs the tracker with the KLT on RVE and sends back the result. Tracker settings are sent
#     from the PC, so the board uses exactly what vo_desktop.cfg / the keys say. ~30 frames/s.
#
#     Usage: ./scripts/synth_usb.sh                      — flight from desktop/vo_desktop.cfg
#            ./scripts/synth_usb.sh другой.cfg [keys]     — another settings file
#            ./scripts/synth_usb.sh map.jpg [keys]        — snapshot + keys (as vo_desktop)
#     Keys for the board: --rve-mineig N (RVE point "stickiness" threshold, default 100).
#     Needs the USB network: board 172.32.0.93, PC 172.32.0.100 (see CLAUDE.md), ssh alias luckfox-usb.
source "$(dirname "$0")/common.sh"
USB_IP=${USB_IP:-172.32.0.93}
USB_HOST=${USB_HOST:-luckfox-usb}
RDIR=$REMOTE_DIR/synth
cd "$PROJECT_DIR"
[ -f build/vo_synth ] || { echo "build/vo_synth not found: BUILD_TYPE=Release ./scripts/build.sh"; exit 1; }
[ -f desktop/build/vo_desktop ] || { echo "desktop/build/vo_desktop not found: ./desktop/build.sh"; exit 1; }
ping -c 1 -W 2 $USB_IP > /dev/null 2>&1 || { echo "board is not reachable over USB ($USB_IP)"; exit 1; }

# The board: fresh program, stop an old listener, start a new one (its messages go to this terminal).
ssh $SSH_OPTS $USB_HOST "mkdir -p $RDIR; killall -q vo_synth; true" || exit 1
scp -q $SSH_OPTS build/vo_synth $USB_HOST:$RDIR/ || exit 1
ssh $SSH_OPTS $USB_HOST "cd $RDIR && ./vo_synth --listen 9000" 2>&1 \
    | grep --line-buffered -E '^vo_synth|failed|error' &
SSH_PID=$!
sleep 2     # wait until the board is listening

# The PC: the usual stand, but the tracker is on the board.
./desktop/build/vo_desktop "$@" --board $USB_IP
sleep 1     # let the board print its last lines
ssh $SSH_OPTS $USB_HOST "killall -q vo_synth; true"     # if vo_desktop failed, vo_synth is still waiting
wait $SSH_PID 2>/dev/null
