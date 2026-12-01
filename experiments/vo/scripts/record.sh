#!/bin/bash
# 7) Record video from the board camera to video/<name>.mp4 (1920x1080, 30 fps, H.264).
#    The board encodes with the hardware encoder (cam2h264), the stream goes over ssh.
#    Usage: ./scripts/record.sh [name] [Mbit/s]     Ctrl+C stops the recording.
#    Watch: ffplay video/<name>.mp4
source "$(dirname "$0")/common.sh"
NAME=${1:-$(date +%Y%m%d_%H%M%S)}
MBPS=${2:-8}
mkdir -p "$PROJECT_DIR/video"
RAW=$PROJECT_DIR/video/$NAME.h264
MP4=$PROJECT_DIR/video/$NAME.mp4

scp -q $SSH_OPTS "$PROJECT_DIR/build/cam2h264" $BOARD:$REMOTE_DIR/ || exit 1
echo "recording to video/$NAME.mp4, Ctrl+C to stop"
# Ctrl+C must not cut ssh in the middle of a frame (the last frame would be broken):
# ssh ignores Ctrl+C, and the script asks cam2h264 on the board to stop after the current frame.
trap 'ssh $SSH_OPTS $BOARD "killall -INT cam2h264"' INT
# stdout = H.264 stream into the file; stderr: keep only our lines, drop rockit/mpp logs
(trap '' INT; exec ssh $SSH_OPTS $BOARD "$REMOTE_DIR/cam2h264 -b $MBPS") > "$RAW" \
    2> >(trap '' INT; exec grep --line-buffered -E '^(cam2h264|frame|VIDIOC|encode|RK_)' >&2) &
SSH_PID=$!
while ! wait $SSH_PID; do kill -0 $SSH_PID 2>/dev/null || break; done   # wait survives Ctrl+C
trap - INT

# raw H.264 has no timestamps: put it into .mp4 with 30 fps (no re-encoding)
ffmpeg -hide_banner -loglevel error -y -framerate 30 -i "$RAW" -c copy "$MP4" && rm -f "$RAW"
echo "saved: video/$NAME.mp4 ($(du -h "$MP4" | cut -f1))"
echo "watch: ffplay video/$NAME.mp4"
