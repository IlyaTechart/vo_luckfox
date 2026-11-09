#!/bin/bash
# 11) Watch a synthetic flight ON THE BOARD (vo_synth --stream 1): the same picture as the PC test stand windows —
#     frame with points and text on the left, path (green — truth, red — vo) on the right — as H.264 over ssh
#     into an ffplay window. KLT runs on the board's RVE. The board draws ~3 frames/s, so it looks like slow motion.
#     Usage: ./scripts/synth_view.sh map.jpg [vo_desktop keys ...]   (snapshot name from the snapshot folder)
#     Example: ./scripts/synth_view.sh 1920x1080_desert3.jpg --rve-mineig 30
#     Stop: close the ffplay window or Ctrl+C. The run summary is printed in the terminal at the end.
source "$(dirname "$0")/common.sh"
IMG_DIR="/mnt/c/Users/q/Desktop/Visual Odometry/imagenes"
RDIR=$REMOTE_DIR/synth
[ -n "$1" ] || { echo "usage: $0 map.jpg [keys...]"; exit 1; }
MAP="$(basename "$1")"; shift
[ -f "$IMG_DIR/$MAP" ] || { echo "no snapshot $IMG_DIR/$MAP"; exit 1; }
cd "$PROJECT_DIR"
[ -f build/vo_synth ] || { echo "build/vo_synth not found: BUILD_TYPE=Release ./scripts/build.sh"; exit 1; }

# The same flight as scripts/synth_board.sh, but a whole figure-eight lap (30.6 s of flight).
DEFAULT=(-w 960 -h 540 --fov 60 --crop 100,100,0,0 --size 0.9 --scale 0.35 --yaw-follow 1 --bank 20
         --tilt 2 --tilt-hz 0.5 --fps 30 --blur 0.3 --blur-k 2 --noise 2 --shake 2 --shake-rot 0.5 --shake-hz 15
         --period 30.6 --dur 30.6 --gyro 1 --gyro-scale 0 --fdw 240 --feig 0.0001 --auto-tune 1 --fill-async 1
         --seed 1 --nolog 1)

ssh $SSH_OPTS $BOARD "mkdir -p $RDIR" || exit 1
scp -q $SSH_OPTS build/vo_synth $BOARD:$RDIR/ || exit 1
if ! ssh $SSH_OPTS $BOARD "test -f $RDIR/$MAP"; then
    echo "copying $MAP to the board"
    scp -q $SSH_OPTS "$IMG_DIR/$MAP" $BOARD:$RDIR/ || exit 1
fi
ssh $SSH_OPTS $BOARD "cd $RDIR && ./vo_synth $MAP ${DEFAULT[*]} $* --stream 1" \
    2> >(grep --line-buffered -vE 'RKSock|^RT|rockit|cmpi|mpp|^\s*$' >&2) |
    ffplay -hide_banner -loglevel fatal -window_title "vo_synth on the board: $MAP" -fflags nobuffer -flags low_delay -f h264 -
# ffplay closed: stop the run on the board too
ssh $SSH_OPTS $BOARD "killall -q -INT vo_synth; true"
