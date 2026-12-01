"""Проверка пропуска кадров через штатный цикл ПК-стенда."""
import csv
from pathlib import Path
import subprocess
import sys
import tempfile


def run(root, realtime, prep):
    out = root / "trace.csv"
    subprocess.run([sys.argv[1], str(root / "map.pgm"), "-w", "160", "-h", "90",
                    "--crop", "0,0,0,0", "--scale", "0.35", "--dur", "1",
                    "--fps", "30", "--gyro", "1", "--vo-mode", "phase", "--phase-width", "64",
                    "--realtime", str(realtime), "--cam-queue", "1", "--prep-ms", str(prep),
                    "--nogui", "1", "--nolog", "1", "--csv", str(out)], check=True)
    with out.open() as stream:
        return list(csv.DictReader(stream))


with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    (root / "map.pgm").write_bytes(b"P5\n640 640\n255\n" + bytes(range(256)) * 1600)
    normal = run(root, 0, 100)
    fast = run(root, 1, 0)
    slow = run(root, 1, 100)
    again = run(root, 1, 100)
    assert len(normal) == len(fast) == len(slow) == 31
    assert all(r["dropped"] == "0" for r in normal + fast)
    assert [(r["vo_x"], r["vo_y"]) for r in normal] == [(r["vo_x"], r["vo_y"]) for r in fast]
    assert [r["lat_ms"] for r in slow] == [r["lat_ms"] for r in again]
    assert 0 < sum(int(r["dropped"]) for r in slow) < len(slow) - 1
    for i, row in enumerate(slow):
        if row["dropped"] == "1":
            assert row["mode"] == "DROP" and float(row["lat_ms"]) == 0
            assert (row["vo_x"], row["vo_y"]) == (slow[i-1]["vo_x"], slow[i-1]["vo_y"])
        else:
            assert float(row["lat_ms"]) + 0.06 >= 100 + float(row["rv1106_est_ms"])
