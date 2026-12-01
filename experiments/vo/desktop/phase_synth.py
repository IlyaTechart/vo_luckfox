#!/usr/bin/env python3
"""Параллельные прогоны phase_synth и подбор порогов по сохранённым измерениям."""
import argparse
import concurrent.futures
import csv
import datetime
import json
import math
from pathlib import Path
import statistics
import subprocess
import time

ROOT = Path(__file__).resolve().parent.parent
DESKTOP = ROOT / "desktop"
BINARY = DESKTOP / "build" / "phase_synth"
MAPS = Path("/mnt/c/Users/q/Desktop/Visual Odometry/imagenes")


def run_job(job):
    scenario, map_name, width, seed, frames, directory, timeout = job
    name = f"{scenario}_{map_name}_{width}_{seed}"
    output = directory / f"{name}.csv"
    command = [str(BINARY), str(MAPS / map_name), str(output), str(width),
               str(frames), scenario, str(seed)]
    started = time.monotonic()
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            text=True, timeout=timeout)
    if result.returncode:
        raise RuntimeError(f"{name}: код {result.returncode}: {result.stderr}")
    return name, time.monotonic() - started


def percentile(values, fraction):
    if not values:
        return float("nan")
    values = sorted(values)
    return values[min(len(values) - 1, round(fraction * (len(values) - 1)))]


def metrics(rows, response=0.0, overlap=0.0, psr=0.0):
    accepted = [r for r in rows if r["response"] >= response and
                r["overlap"] >= overlap and r["psr"] >= psr]
    errors = [r["error"] for r in accepted]
    return {
        "response": response,
        "overlap": overlap,
        "psr": psr,
        "coverage": len(accepted) / len(rows) if rows else 0,
        "rmse": math.sqrt(statistics.fmean(e * e for e in errors)) if errors else None,
        "median": statistics.median(errors) if errors else None,
        "p95": percentile(errors, 0.95),
        "false_2px": statistics.fmean(e > 2 for e in errors) if errors else None,
        "false_5px": statistics.fmean(e > 5 for e in errors) if errors else None,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, default=16)
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--time-limit", type=float, default=1200,
                        help="общий предел параллельных прогонов, секунды")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not BINARY.exists():
        raise SystemExit(f"Нет {BINARY}; сначала соберите ./desktop/build.sh")
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    directory = args.output or DESKTOP / "logs" / f"phase_synth_{stamp}"
    directory.mkdir(parents=True, exist_ok=False)
    scenarios = []
    for scenario in ("translation", "yaw", "tilt", "combined"):
        for map_name in ("1920x1080_town.jpg", "1920x1080_forest.jpg",
                         "1920x1080_desert2.jpg", "1920x1080_mountain_2.jpg"):
            scenarios.append((scenario, map_name))
    scenarios.extend([
        ("stationary", "1920x1080_town.jpg"),
        ("yaw_fast", "1920x1080_town.jpg"),
        ("yaw_fast", "1920x1080_desert2.jpg"),
        ("tilt_far", "1920x1080_town.jpg"),
        ("tilt_far", "1920x1080_desert2.jpg"),
        ("noise", "1920x1080_town.jpg"),
        ("noise", "1920x1080_forest.jpg"),
        ("gyro", "1920x1080_town.jpg"),
    ])
    jobs = [(scenario, map_name, width, seed, args.frames, directory, args.time_limit)
            for scenario, map_name in scenarios for width in (64, 128) for seed in (1, 2)]
    started = time.monotonic()
    durations = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = [pool.submit(run_job, job) for job in jobs]
        for future in concurrent.futures.as_completed(futures):
            name, duration = future.result()
            durations[name] = duration
            print(f"{name}: {duration:.1f} с", flush=True)
            if time.monotonic() - started > args.time_limit:
                raise TimeoutError("Превышен общий предел прогонов")
    elapsed = time.monotonic() - started

    all_rows = []
    combined = directory / "measurements.csv"
    with combined.open("w", newline="") as destination:
        writer = None
        for scenario, map_name, width, seed, _, _, _ in jobs:
            path = directory / f"{scenario}_{map_name}_{width}_{seed}.csv"
            with path.open(newline="") as source:
                reader = csv.DictReader(source)
                if writer is None:
                    writer = csv.DictWriter(destination, fieldnames=reader.fieldnames)
                    writer.writeheader()
                for row in reader:
                    for key in ("true_dx", "true_dy", "dx", "dy", "error", "response",
                                "overlap", "crop", "psr", "ms", "integer_dx", "integer_dy",
                                "opencv_dx", "opencv_dy"):
                        row[key] = float(row[key])
                    writer.writerow(row)
                    all_rows.append(row)
    summary = {}
    groups = sorted(set((r["method"], int(r["pw"])) for r in all_rows))
    with (directory / "thresholds.csv").open("w", newline="") as destination:
        fields = ["method", "pw", "response", "overlap", "psr", "coverage", "rmse",
                  "median", "p95", "false_2px", "false_5px"]
        writer = csv.DictWriter(destination, fieldnames=fields)
        writer.writeheader()
        for method, width in groups:
            rows = [r for r in all_rows if r["method"] == method and int(r["pw"]) == width]
            variants = []
            for response in (0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7):
                for overlap in (0, 0.2, 0.4, 0.6, 0.8):
                    for psr in (0, 5, 10, 20, 40, 80):
                        value = metrics(rows, response, overlap, psr)
                        value.update(method=method, pw=width)
                        writer.writerow(value)
                        variants.append(value)
            eligible = [v for v in variants if v["coverage"] >= 0.75 and v["rmse"] is not None]
            best = min(eligible, key=lambda v: v["rmse"]) if eligible else metrics(rows)
            summary[f"{method}_{width}"] = {
                "raw": metrics(rows),
                "best_75pct": best,
                "mean_ms": statistics.fmean(r["ms"] for r in rows),
            }
    scenario_summary = {}
    for scenario in sorted(set(r["scenario"] for r in all_rows)):
        for method in ("absolute", "relative", "relative_mask"):
            rows = [r for r in all_rows if r["scenario"] == scenario and r["method"] == method]
            scenario_summary[f"{scenario}_{method}"] = metrics(rows, 0.2, 0.4, 5)
    report = {
        "jobs": len(jobs), "measurements": len(all_rows), "elapsed_s": elapsed,
        "frames_per_job": args.frames, "durations_s": durations,
        "summary": summary, "scenario_at_response_0.2_overlap_0.4_psr_5": scenario_summary,
    }
    (directory / "summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"\nГотово: {len(jobs)} прогонов, {len(all_rows)} измерений, {elapsed:.1f} с")
    print(f"Данные: {directory}")
    for name, value in summary.items():
        raw, best = value["raw"], value["best_75pct"]
        print(f"{name:20s} RMSE {raw['rmse']:7.3f}  E>2px {raw['false_2px']:6.1%}  "
              f"пороги R={best['response']:.1f} O={best['overlap']:.1f} P={best['psr']:.0f}: "
              f"RMSE {best['rmse'] if best['rmse'] is not None else float('nan'):7.3f}, "
              f"покрытие {best['coverage']:.1%}")


if __name__ == "__main__":
    main()
