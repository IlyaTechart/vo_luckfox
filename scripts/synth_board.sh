#!/bin/bash
# 10) Synthetic flight ON THE BOARD (vo_synth): the PC test stand (desktop/vo_desktop.cpp + synth.cpp) built
#     for the board, but KLT runs on the hardware RVE, as in vo. Shows how the real board path behaves
#     (RVE window, its MinEigThr, shift-only guess, timing) on the same Google Earth snapshots as the PC stand.
#
#     The board draws frames slowly (~0.3 s per frame), so a run is not real time: 10 s of flight ~ 1.5 min.
#
#     Usage: ./scripts/synth_board.sh [--pc] [map.jpg ...] [vo_desktop keys ...]
#       map.jpg   snapshot names from the snapshot folder (default: all 1920x1080_*.jpg); missing ones
#                 are copied to the board automatically
#       --pc      also run the same flight on the PC (OpenCV KLT) and print both side by side
#       keys      any vo_desktop keys, they override the defaults below, e.g. --dur 30 --auto-tune 0 --seed 2
#     Example: ./scripts/synth_board.sh --pc 1920x1080_desert3.jpg 1920x1080_town.jpg --auto-tune 0
#     Result: table in the terminal + desktop/logs/board_<date_time>/ (full output of every run, summary.md)
source "$(dirname "$0")/common.sh"
IMG_DIR="/mnt/c/Users/q/Desktop/Visual Odometry/imagenes"
RDIR=$REMOTE_DIR/synth

# Flight "like a small plane" (as desktop/sweep.py --scenario plane), 10 s of a 30.6 s figure-eight.
# --blur-k 2: motion blur from 2 camera positions instead of 8 — the board draws frames 4x faster.
DEFAULT=(-w 960 -h 540 --fov 60 --crop 100,100,0,0 --size 0.9 --scale 0.35 --yaw-follow 1 --bank 20
         --tilt 2 --tilt-hz 0.5 --fps 30 --blur 0.3 --blur-k 2 --noise 2 --shake 2 --shake-rot 0.5 --shake-hz 15
         --period 30.6 --dur 10 --gyro 1 --gyro-scale 0 --fdw 240 --feig 0.0001 --auto-tune 1 --fill-async 1
         --seed 1 --nogui 1 --nolog 1)

MAPS=(); KEYS=(); PC=0
for a in "$@"; do
    case "$a" in
        --pc) PC=1 ;;
        *.jpg|*.png|*.JPG|*.PNG) MAPS+=("$(basename "$a")") ;;
        *) KEYS+=("$a") ;;
    esac
done
if [ ${#MAPS[@]} -eq 0 ]; then
    while IFS= read -r f; do MAPS+=("$(basename "$f")"); done < <(ls "$IMG_DIR"/1920x1080_*.jpg)
fi

cd "$PROJECT_DIR"
[ -f build/vo_synth ] || { echo "build/vo_synth not found: BUILD_TYPE=Release ./scripts/build.sh"; exit 1; }
[ $PC = 0 ] || [ -f desktop/build/vo_desktop ] || { echo "desktop/build/vo_desktop not found: ./desktop/build.sh"; exit 1; }
OUT="$PROJECT_DIR/desktop/logs/board_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"

# Program and the snapshots the board does not have yet.
ssh $SSH_OPTS $BOARD "mkdir -p $RDIR" || exit 1
scp -q $SSH_OPTS build/vo_synth $BOARD:$RDIR/ || exit 1
HAVE=$(ssh $SSH_OPTS $BOARD "ls $RDIR")
for m in "${MAPS[@]}"; do
    [ -f "$IMG_DIR/$m" ] || { echo "no snapshot $IMG_DIR/$m"; exit 1; }
    if ! grep -qx "$m" <<< "$HAVE"; then
        echo "copying $m to the board"
        scp -q $SSH_OPTS "$IMG_DIR/$m" $BOARD:$RDIR/ || exit 1
    fi
done
echo "keys: ${DEFAULT[*]} ${KEYS[*]}" | tee "$OUT/keys.txt"

# One line of the result: OK %, mean (rms) position error in % of path, tracker time.
result() {
    awk '/^frames /{ok=$6}
         /^tracker time/{trk=$5}
         /^path length/{len=$3}
         /^position error/{for(i=1;i<=NF;i++) if($i=="rms") rms=$(i+1)}
         END{ if (len>0) printf "OK %5s %%  error %7.3f %%  tracker %5s ms", ok, 100*rms/len, trk; else printf "failed" }' "$1"
}

for m in "${MAPS[@]}"; do
    n="${m%.*}"
    if [ $PC = 1 ]; then     # the PC runs in parallel while the board is busy
        ./desktop/build/vo_desktop "$IMG_DIR/$m" "${DEFAULT[@]}" "${KEYS[@]}" > "$OUT/${n}_pc.txt" 2>&1 &
    fi
    ssh $SSH_OPTS $BOARD "cd $RDIR && ./vo_synth $m ${DEFAULT[*]} ${KEYS[*]}" 2>&1 \
        | grep -vE 'RKSock|^RT|rockit|cmpi' > "$OUT/${n}_board.txt"
    wait
    line="$(printf '%-26s board: %s' "$n" "$(result "$OUT/${n}_board.txt")")"
    [ $PC = 1 ] && line="$line   |   PC: $(result "$OUT/${n}_pc.txt")"
    echo "$line" | tee -a "$OUT/summary.md"
done
echo "saved: $OUT"
