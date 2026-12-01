"""Сравнить треки в метрах на общей временной сетке; GPS читается только здесь."""
from pathlib import Path
import csv
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "flight008_phase_sizes"))
from score import gps_positions, error_integral


def compare(folder):
    gps_t, gps_xy = gps_positions()
    output = csv.writer(sys.stdout)
    output.writerow(("first_frame", "last_frame", "algorithm", "frames", "gps_m", "vo_m",
                     "rmse_m", "finish_m", "ok_pct", "tracker_mean_ms", "tracker_p95_ms"))
    for name in ("phase", "ccorr"):
        run = folder / name
        track = np.genfromtxt(run / "track.csv", delimiter=",", names=True, dtype=None, encoding="utf-8")
        timing = np.genfromtxt(run / "time64.csv", delimiter=",", names=True)
        meta = np.loadtxt(run / "meta.txt")
        np.testing.assert_array_equal(track["id"], meta[:, 0])
        np.testing.assert_array_equal(track["id"], timing["id"])
        np.testing.assert_allclose(track["t"], meta[:, 1], rtol=0, atol=1e-8)
        for first, last in ((1050, 2970), (6300, 7800)):
            use = (track["id"] >= first) & (track["id"] <= last)
            stamps = track["t"][use]
            assert gps_t[0] <= stamps[0] < stamps[-1] <= gps_t[-1]
            assert meta[use][0, 3] == 1
            grid = np.union1d(stamps, gps_t[(gps_t > stamps[0]) & (gps_t < stamps[-1])])
            gps = np.interp(grid, gps_t, gps_xy)
            rotation = np.exp(-1j * np.deg2rad(meta[use][0, 6]))
            vo = np.interp(grid, stamps, rotation * (track["x"][use] + 1j * track["y"][use]))
            residual = (vo-vo[0]) - (gps-gps[0])
            times = timing["tracker_ms"][use]
            row = (sum(abs(np.diff(gps))), np.ptp(track["dist"][use]),
                   np.sqrt(error_integral(grid, residual) / np.ptp(grid)), abs(residual[-1]),
                   100*timing["accepted"][use].mean(), times.mean(), np.percentile(times, 95))
            output.writerow((first, last, name, len(stamps), *(round(x, 3) for x in row)))


if __name__ == "__main__":
    compare(Path(sys.argv[1]))
