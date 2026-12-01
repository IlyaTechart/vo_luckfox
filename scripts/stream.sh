#!/bin/bash
# 6) Run vo on the board with the debug video (vo -s) and show it on the PC in an ffplay window.
#    The board encodes the debug picture to H.265, the stream goes over ssh into ffplay.
#    Settings: vo.cfg from the project is copied to the board and read by vo at start.
#    Usage: ./scripts/stream.sh                 — only show
#           ./scripts/stream.sh -r [name]       — show and also save to video/<name>.mp4
#                                                 (name defaults to debug_<date_time>)
#           ./scripts/stream.sh [-r name] -fq 0.01 ...  — extra vo keys, they override vo.cfg
#    Stop: close the ffplay window or Ctrl+C.
source "$(dirname "$0")/common.sh"

REC=""
if [ "$1" = "-r" ]; then
    shift
    NAME=debug_$(date +%Y%m%d_%H%M%S)
    if [ -n "$1" ] && [ "${1#-}" = "$1" ]; then NAME=$1; shift; fi
    mkdir -p "$PROJECT_DIR/video"
    REC="$PROJECT_DIR/video/$NAME"
    echo "recording to video/$NAME.mp4"
fi

ssh $SSH_OPTS "$BOARD" sh -s < "$PROJECT_DIR/scripts/board/flight_control.sh" || exit 1
"$PROJECT_DIR/scripts/send_services.sh" "$BOARD" || exit 1
scp -q $SSH_OPTS "$PROJECT_DIR/build/$APP" "$PROJECT_DIR/$APP.cfg" $BOARD:$REMOTE_DIR/ || exit 1
# stdout of vo = H.265 into ffplay (and into a file with -r); stderr: our lines only, rockit logs filtered out
ssh $SSH_OPTS $BOARD "$REMOTE_DIR/$APP -s $*" \
    2> >(grep --line-buffered -E '^(vo|frame|track|stream|camera|h265enc|RK_|VIDIOC)' >&2) |
    { if [ -n "$REC" ]; then tee "$REC.h265"; else cat; fi; } |
    ffplay -hide_banner -loglevel error -window_title "vo debug" \
           -fflags nobuffer -flags low_delay -framerate 30 -f hevc -
# ffplay is closed: make sure vo on the board has stopped too
ssh $SSH_OPTS "$BOARD" sh -s < "$PROJECT_DIR/scripts/board/flight_control.sh" || exit 1

if [ -n "$REC" ] && [ -s "$REC.h265" ]; then
    # raw H.265 has no timestamps: the debug video runs at ~24 fps, so pack it as 24 fps (no re-encoding)
    ffmpeg -hide_banner -loglevel error -y -framerate 24 -i "$REC.h265" -c copy -tag:v hvc1 "$REC.mp4" && rm -f "$REC.h265"
    echo "saved: video/$(basename "$REC").mp4 ($(du -h "$REC.mp4" | cut -f1))"
fi
