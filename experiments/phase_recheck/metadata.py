"""Подготовить метки экспозиций, углы и высоты записи 001 для replay_board."""
import csv
from pathlib import Path
import sys

flight = Path(sys.argv[1])

def rows(name):
    """Пропустить комментарий перед заголовком track.csv."""
    with (flight / name).open() as stream:
        yield from csv.DictReader(line for line in stream if not line.startswith("#"))

frames = {int(r["frame"]): r for r in rows("frames.csv")}
heights = {int(r["frame"]): r["frame_fc_m"] for r in rows("track.csv")}
with open("meta.txt", "w") as out:
    for i, entry in enumerate(rows("video_index.csv")):
        frame = int(entry["frame"])
        assert i == frame == int(entry["video_index"])
        r = frames[frame]
        imu = bool(r["roll_deg"]) and (r["sync_valid"] == "1" or 0 <= float(r["mav_age_ms"]) < 200)
        print(frame, int(entry["capture_ns"]) / 1e9, 1, int(imu),
              *(r[k] or 0 for k in ("roll_deg", "pitch_deg", "yaw_deg")),
              heights[frame], r["sync_epoch"], file=out)

with open("laser.txt", "w") as out:
    for r in rows("range.csv"):
        if r["kind"] == "RX" and r["result"] in ("ok", "no_value"):
            print(int(r["mono_ns"]) / 1e9, r["mm"] if r["result"] == "ok" else -1,
                  r["session"], r["seq"], file=out)
