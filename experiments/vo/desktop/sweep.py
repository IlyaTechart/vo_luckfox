#!/usr/bin/env python3
"""
@file sweep.py
@brief Перебор настроек поиска точек на ПК-стенде: какой коэффициент на какой поверхности что меняет.

Идея: берём «базовый» набор (как на плате) и меняем ОДИН коэффициент за раз (-fdw, -fq, -fcq, -feig,
-fedge), плюс несколько сочетаний. Каждый вариант прогоняется на каждом снимке (поверхности) с несколькими
seed (разное дрожание, болтанка и шум), результаты усредняются.

Чтобы поверхности сравнивались честно, скорость полёта на всех снимках одна и та же: сначала короткий
пробный запуск узнаёт скорость при --period 60, потом период пересчитывается под нужную скорость
(иначе на маленьком снимке камера ползёт, а на большом — летит). Прогон длится один круг «восьмёрки»
(в конце — возврат в начальную точку), но не дольше --max-dur.

Сценарии полёта (--scenario):
  plane  — «как маленький самолёт»: нос по курсу (развороты на петлях), крен до 20° в поворотах, болтанка
           ±2°, дрожание мотора 15 Гц, смаз, шум; гироскоп включён и идеальный (меряем только зрение).
           Камера 960×540 видит участок 336×189 px снимка (--scale 0.35) — снимки 1920×1080 помещаются.
  simple — упрощённый: нос не разворачивается, без крена, болтанка 1° (первый перебор 04.11).

Масштаб -fdw: на стенде кадр 960×540, на плате 1920×1080 — значение для платы = 2 × значение стенда
(стенд 160 = плата 320, копия меньше кадра в 6 раз).

Запуск (из папки проекта или desktop/):
    python3 desktop/sweep.py                       # все снимки из папки imagenes, сценарий plane
    python3 desktop/sweep.py --maps 1920x1080_forest.jpg --seeds 1 2 3 --speed 320 -j 8
Итог: desktop/logs/sweep_<дата_время>.md (сводка + таблицы) и .csv (все прогоны).
"""
import argparse, concurrent.futures as cf, csv, datetime, os, re, subprocess, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))           # .../desktop
EXE = os.path.join(HERE, "build", "vo_desktop")             # программа стенда
MAP_DIR = "/mnt/c/Users/q/Desktop/Visual Odometry/imagenes" # снимки Google Earth

BASE = {"fdw": 160, "fq": 0.02, "fcq": 0.1, "feig": 0.0001, "fedge": 0.2, "auto": 0}   # как на плате (fdw ×2);
# auto — автоподстройка feig/fdw (--auto-tune): в переборах порогов выключена, иначе она меняет то, что перебираем
GRID = {                                                    # по одному коэффициенту от базы
    "fdw":   [120, 192, 240, 320, 480],                     # плата: 240, 384, 480, 640, 960
    "fq":    [0.005, 0.05],
    "fcq":   [0.03, 0.3],
    "feig":  [0.00003, 0.00005, 0.0002],
    "fedge": [0.1, 0.3],
}
AUTO_VARIANTS = [                                           # режим --mode auto: постоянные пороги против автоподстройки
    {"fdw": 240, "feig": 0.0001, "auto": 0},                # как сейчас в vo.cfg (плата 480 / 1e-4)
    {"fdw": 320, "feig": 0.00003, "auto": 0},               # лучшее постоянное по перебору 05.11 (плата 640 / 3e-5)
    {"fdw": 240, "feig": 0.0001, "auto": 1},                # автоподстройка от vo.cfg
    {"fdw": 160, "feig": 0.0001, "auto": 1},                # автоподстройка от самого дешёвого (плата 320 / 1e-4)
]
COMBOS = [                                                  # сочетания самых полезных изменений
    {"fdw": 240, "feig": 0.00005},
    {"fdw": 320, "feig": 0.00005},
    {"fdw": 240, "fedge": 0.1},
]
# Полёт и помехи, общие для всех прогонов (период и длительность добавляются отдельно).
COMMON = ["-w", "960", "-h", "540", "--fov", "60", "--crop", "100,100,0,0", "--size", "0.9",
          "--gyro", "1", "--gyro-scale", "0", "--gyro-noise", "0", "--gyro-bias", "0", "--nogui", "1", "--nolog", "1"]
SCENARIOS = {
    "plane":  ["--scale", "0.35", "--yaw-follow", "1", "--bank", "20", "--tilt", "2", "--tilt-hz", "0.5",
               "--fps", "30", "--blur", "0.3", "--noise", "2", "--shake", "2", "--shake-rot", "0.5", "--shake-hz", "15"],
    "simple": ["--scale", "1", "--yaw-follow", "0", "--rot", "5", "--bank", "0", "--tilt", "1", "--tilt-hz", "0.5",
               "--fps", "20", "--blur", "0.3", "--noise", "1", "--shake", "5", "--shake-rot", "1", "--shake-hz", "8"],
}
KEYS = ["rmse", "maxe", "drift", "ok", "lost_max", "refs", "pts", "inl", "cells", "rms", "feig_avg", "fdw_avg"]
# что собираем с прогона; feig_avg / fdw_avg — средние пороги за полёт (меняются при автоподстройке; fdw — плата)
# rmse / maxe — средняя (rms) и наибольшая ошибка положения за весь полёт, % пути: главная метрика.
# drift — ошибка в конце круга; обманчива при долгой потере (путь стоит у старта, а круг кончается там же).
FDW_GRID = [120, 160, 240, 320, 480]            # режим --mode grid: fdw стенда (плата: 240, 320, 480, 640, 960)
FEIG_GRID = [0.00003, 0.00005, 0.0001, 0.0002]  # …каждое с каждым feig


def vname(params):
    """
    @brief Короткое имя варианта: «база» или то, чем он отличается от базы (fdw — в значениях платы).
    @param params словарь коэффициентов
    @return строка, например «fdw 480 + feig 5e-05»
    """
    diff = []
    for k in BASE:
        if k != "auto" and params[k] != BASE[k]:
            diff.append("%s %g" % (k, params[k] * 2 if k == "fdw" else params[k]))
    name = " + ".join(diff) if diff else "база"
    return ("АВТО от " + name) if params.get("auto") else name


def run_one(flight, map_path, period, dur, seed, params, tmpdir):
    """
    @brief Один прогон vo_desktop.
    @param flight   ключи полёта (COMMON + сценарий)
    @param map_path путь к снимку
    @param period   --period, с
    @param dur      --dur, с
    @param seed     --seed
    @param params   словарь коэффициентов поиска точек
    @param tmpdir   папка для временного CSV
    @return словарь с итогами (дрейф, доля OK, средние по кадрам) или None, если прогон не удался
    """
    fd, csv_path = tempfile.mkstemp(suffix=".csv", dir=tmpdir)
    os.close(fd)
    cmd = [EXE, map_path] + flight + ["--period", "%.2f" % period, "--dur", "%.2f" % dur, "--seed", str(seed),
                                      "--csv", csv_path]
    for k, v in params.items():
        cmd += ["--auto-tune" if k == "auto" else "--" + k, str(v)]
    out = subprocess.run(cmd, capture_output=True, text=True).stdout
    r = {}
    m = re.search(r"OK ([\d.]+) %, PRED (\d+), LOST (\d+) \(longest (\d+)", out)
    d = re.search(r"verdict: drift ([\d.]+) %", out)
    refs = re.search(r"reference frames (\d+)", out)
    plen = re.search(r"path length (\d+) px", out)
    perr = re.search(r"max ([\d.]+) px, rms ([\d.]+) px", out)
    if not (m and d and refs and plen and perr):
        os.remove(csv_path)
        return None
    r["ok"], r["lost_max"] = float(m.group(1)), int(m.group(4))
    r["drift"], r["refs"] = float(d.group(1)), int(refs.group(1))
    L = max(float(plen.group(1)), 1.0)
    r["maxe"], r["rmse"] = 100 * float(perr.group(1)) / L, 100 * float(perr.group(2)) / L
    # Средние по кадрам из CSV: сколько точек, согласных, ячеек; разброс rms — только по OK-кадрам.
    pts = inl = cells = n = 0
    rms = nr = 0
    feig = fdw = 0.0
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            pts += int(row["points"]); inl += int(row["inliers"]); cells += int(row["cells"]); n += 1
            feig += float(row.get("feig") or 0); fdw += 2 * float(row.get("fdw") or 0)
            if row["mode"] == "OK":
                rms += float(row["rms"]); nr += 1
    os.remove(csv_path)
    r["pts"], r["inl"], r["cells"] = pts / max(n, 1), inl / max(n, 1), cells / max(n, 1)
    r["feig_avg"], r["fdw_avg"] = feig / max(n, 1), fdw / max(n, 1)
    r["rms"] = rms / max(nr, 1)
    return r


def probe_period(flight, map_path, speed):
    """
    @brief Подобрать --period, при котором наибольшая скорость полёта = speed px/с (пикселей камеры).
    @return период в секундах или None (снимок не подходит: мал для камеры и т.п.)
    """
    res = subprocess.run([EXE, map_path] + flight + ["--period", "60", "--dur", "0.2", "--seed", "1"],
                         capture_output=True, text=True)
    m = re.search(r"max speed ([\d.]+) px/s", res.stdout)
    if not m:
        msg = (res.stderr.strip() or res.stdout.strip() or "?").splitlines()[-1]
        print("  %s: skipped (%s)" % (os.path.basename(map_path), msg))
        return None
    return 60.0 * float(m.group(1)) / speed     # скорость обратно пропорциональна периоду


def terrain(name):
    """
    @brief Тип местности по имени снимка: «forest3» → «forest», «mountain_2» → «mountain».
    """
    return re.sub(r"[_\d]+$", "", name) or name


def grid_report(a, flight, stamp, maps, short, variants, A):
    """
    @brief Отчёт режима grid: для каждого типа местности и снимка — таблица «fdw × feig» по средней ошибке.
    @param A средние по seed: A[(снимок, номер варианта)] = {метрика: значение} или None
    @return строки Markdown
    """
    idx = {(v["fdw"], v["feig"]): i for i, v in enumerate(variants)}

    def cell(rs, best):
        """Ячейка таблицы: средняя ошибка, % (жирным — лучшая; «!» — OK < 95 %)."""
        if not rs:
            return "—"
        e = sum(r["rmse"] for r in rs) / len(rs)
        ok = min(r["ok"] for r in rs)
        s = "%.3g" % e + ("!" if ok < 95 else "")
        return "**%s**" % s if abs(e - best) < 1e-12 else s

    def table(names):
        """Таблица fdw (строки, значения платы) × feig (столбцы), средняя ошибка по снимкам names."""
        val = {}
        for key, i in idx.items():
            rs = [A[(nm, i)] for nm in names if A[(nm, i)]]
            val[key] = (rs, sum(r["rmse"] for r in rs) / len(rs) if rs else 1e9)
        best = min(v[1] for v in val.values())
        out = ["| fdw платы \\ feig | " + " | ".join("%g" % fe for fe in FEIG_GRID) + " |",
               "|---|" + "---|" * len(FEIG_GRID)]
        for fd in FDW_GRID:
            out.append("| %d | " % (fd * 2) + " | ".join(cell(val[(fd, fe)][0], best) for fe in FEIG_GRID) + " |")
        bkey = min(val, key=lambda k: val[k][1])
        good = sorted(k for k in val if val[k][1] <= 1.5 * val[bkey][1] + 0.01)
        return out, bkey, good, val

    groups = {}
    for nm in maps:
        groups.setdefault(terrain(short[nm]), []).append(nm)

    L = ["# fdw × feig по типам местности (%s)" % stamp, "",
         "Сценарий %s: `%s`; скорость до %.0f px/с камеры, один круг (≤ %g с), seed %s. Остальное как на плате: "
         "fq %g, fcq %g, fedge %g. **fdw — в значениях платы** (= 2 × стенд)." %
         (a.scenario, " ".join(flight), a.speed, a.max_dur, a.seeds, BASE["fq"], BASE["fcq"], BASE["fedge"]), "",
         "Число в ячейке — **средняя ошибка положения за весь полёт, % пройденного пути** (rms; меньше — лучше), "
         "среднее по seed и снимкам. Жирное — лучшее в таблице; «!» — хотя бы в одном прогоне OK < 95 % "
         "(слежение терялось).", ""]

    # 1. Свод по местностям.
    L += ["## Свод: что лучше на какой местности", "",
          "«Хорошие» — сочетания, у которых ошибка не больше чем в 1,5 раза (+0,01 %) от лучшего.", "",
          "| местность | снимков | лучшее fdw / feig | его ошибка, % | база 320 / 1e-4 | 480 / 1e-4 (vo.cfg) | "
          "хорошие fdw / feig |", "|---|---|---|---|---|---|---|"]
    details = []
    for g in sorted(groups):
        out, bkey, good, val = table(groups[g])
        base, cur = val[(160, 0.0001)][1], val[(240, 0.0001)][1]
        L.append("| %s | %d | %d / %g | %.3g | %.3g | %.3g | %s |" %
                 (g, len(groups[g]), bkey[0] * 2, bkey[1], val[bkey][1], base, cur,
                  ", ".join("%d/%g" % (k[0] * 2, k[1]) for k in good)))
        details += ["### %s (%s)" % (g, ", ".join(short[nm] for nm in groups[g])), ""] + out + [""]
    out, bkey, good, val = table(list(maps))
    L += ["", "**Все снимки вместе:** лучшее fdw %d / feig %g (%.3g %%); хорошие: %s." %
          (bkey[0] * 2, bkey[1], val[bkey][1], ", ".join("%d/%g" % (k[0] * 2, k[1]) for k in good)), ""]
    L += ["## Все снимки вместе", ""] + out + [""]
    L += ["## По типам местности", ""] + details

    # 2. Каждый снимок: таблица и точки.
    L += ["## По снимкам", ""]
    for nm in maps:
        o, bk, gd, vv = table([nm])
        r = A[(nm, idx[bk])]
        L += ["### %s — лучшее %d / %g: ошибка %.3g %%, max %.3g %%, OK %.1f %%, точек %.0f" %
              (short[nm], bk[0] * 2, bk[1], r["rmse"], r["maxe"], r["ok"], r["pts"]), ""] + o + [""]
        pts = ["| точек на кадр | " + " | ".join("%g" % fe for fe in FEIG_GRID) + " |", "|---|" + "---|" * len(FEIG_GRID)]
        for fd in FDW_GRID:
            pts.append("| %d | " % (fd * 2) + " | ".join(
                "%.0f" % A[(nm, idx[(fd, fe)])]["pts"] if A[(nm, idx[(fd, fe)])] else "—" for fe in FEIG_GRID) + " |")
        L += pts + [""]
    return L


def auto_report(a, flight, stamp, maps, short, variants, A):
    """
    @brief Отчёт режима auto: постоянные пороги против автоподстройки, по типам местности и снимкам.
    @return строки Markdown
    """
    names = [("АВТО от " if v.get("auto") else "постоянно ") + "%d / %g" % (v["fdw"] * 2, v["feig"]) for v in variants]
    groups = {}
    for nm in maps:
        groups.setdefault(terrain(short[nm]), []).append(nm)

    def mean(nms, i, key):
        rs = [A[(nm, i)] for nm in nms if A[(nm, i)]]
        return sum(r[key] for r in rs) / len(rs) if rs else float("nan")

    L = ["# Постоянные пороги против автоподстройки (%s)" % stamp, "",
         "Сценарий %s: `%s`; скорость до %.0f px/с камеры, один круг (≤ %g с), seed %s. fdw — в значениях платы." %
         (a.scenario, " ".join(flight), a.speed, a.max_dur, a.seeds), "",
         "Ошибка — средняя ошибка положения за полёт, % пути (меньше — лучше); жирное — лучшее в строке. "
         "OK — доля кадров с измерением (худший из снимков группы).", "",
         "## По типам местности: ошибка, % (OK, %)", "",
         "| местность | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for g in sorted(groups) + ["ВСЕ"]:
        nms = list(maps) if g == "ВСЕ" else groups[g]
        es = [mean(nms, i, "rmse") for i in range(len(variants))]
        best = min(es)
        cells = []
        for i, e in enumerate(es):
            oks = [A[(nm, i)]["ok"] for nm in nms if A[(nm, i)]]
            c = "%.3g (%.0f)" % (e, min(oks) if oks else 0)
            cells.append("**%s**" % c if e == best else c)
        L.append("| %s (%d) | %s |" % (g, len(nms), " | ".join(cells)))
    L += ["", "## По снимкам: ошибка, % / OK, % / точек; для автоподстройки — средние feig и fdw за полёт", "",
          "| снимок | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for nm in maps:
        cells = []
        es = [A[(nm, i)]["rmse"] if A[(nm, i)] else 1e9 for i in range(len(variants))]
        for i in range(len(variants)):
            r = A[(nm, i)]
            if not r:
                cells.append("—"); continue
            c = "%.3g / %.0f / %.0f" % (r["rmse"], r["ok"], r["pts"])
            if variants[i].get("auto"):
                c += " (%.2g, %.0f)" % (r["feig_avg"], r["fdw_avg"])
            cells.append("**%s**" % c if r["rmse"] == min(es) else c)
        L.append("| %s | %s |" % (short[nm], " | ".join(cells)))
    return L


def main():
    ap = argparse.ArgumentParser(description="Sweep feature-detection settings over maps.")
    ap.add_argument("--maps", nargs="*", help="snapshot names in imagenes/ (default: all .jpg/.png)")
    ap.add_argument("--scenario", choices=sorted(SCENARIOS), default="plane")
    ap.add_argument("--seeds", nargs="*", type=int, default=[1, 2])
    ap.add_argument("--speed", type=float, default=320,
                    help="max flight speed, camera px/s (320 = frame width in 3 s)")
    ap.add_argument("--max-dur", type=float, default=150, help="longest run, s (default: one lap)")
    ap.add_argument("--resume", metavar="CSV",
                    help="continue an interrupted sweep: skip runs already in this CSV, append the rest to it")
    ap.add_argument("--mode", choices=["oat", "grid", "auto"], default="oat",
                    help="oat: one coefficient at a time; grid: every fdw with every feig; auto: fixed vs auto-tune")
    ap.add_argument("-j", type=int, default=8, help="parallel runs (8k maps need ~0.5 GB each)")
    a = ap.parse_args()
    flight = COMMON + SCENARIOS[a.scenario]

    names = a.maps or sorted(f for f in os.listdir(MAP_DIR) if f.lower().endswith((".jpg", ".png")))
    maps = {}
    print("probing speed...")
    for nm in names:
        p = nm if os.path.isabs(nm) else os.path.join(MAP_DIR, nm)
        per = probe_period(flight, p, a.speed)
        if per:
            maps[nm] = (p, per, min(per, a.max_dur))
            print("  %-26s period %.1f s, run %.1f s" % (nm, per, maps[nm][2]))

    # Варианты: oat — база, по одному изменённому коэффициенту, сочетания; grid — каждое fdw с каждым feig.
    if a.mode == "grid":
        variants = [dict(BASE, fdw=fd, feig=fe) for fd in FDW_GRID for fe in FEIG_GRID]
    elif a.mode == "auto":
        variants = [dict(BASE, **v) for v in AUTO_VARIANTS]
    else:
        variants = [dict(BASE)]
        for k, vals in GRID.items():
            for v in vals:
                p = dict(BASE); p[k] = v; variants.append(p)
        for c in COMBOS:
            p = dict(BASE); p.update(c); variants.append(p)
    jobs = [(nm, i, seed) for nm in maps for i in range(len(variants)) for seed in a.seeds]

    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    logdir = os.path.join(HERE, "logs")
    os.makedirs(logdir, exist_ok=True)
    csv_path = os.path.join(logdir, "sweep_%s.csv" % stamp)
    # Продолжение прерванного перебора: готовые прогоны берём из старого CSV, остальные дописываем в него же.
    res = {}
    if a.resume:
        csv_path = a.resume
        stamp = re.sub(r"^sweep_|\.csv$", "", os.path.basename(csv_path))
        key = {(tuple(v[k] for k in BASE)): i for i, v in enumerate(variants)}
        with open(csv_path) as f:
            for row in csv.DictReader(f):
                i = key.get(tuple(float(row.get(k) or 0) for k in BASE))
                if i is None or row["map"] not in maps:
                    continue
                res[(row["map"], i, int(row["seed"]))] = \
                    None if row[KEYS[0]] == "fail" else {x: float(row.get(x) or 0) for x in KEYS}
        print("resume: %d runs already done in %s" % (len(res), csv_path))
    todo = [j for j in jobs if j not in res]
    print("%d runs (%d maps x %d variants x %d seeds), %d to do, %d in parallel" %
          (len(jobs), len(maps), len(variants), len(a.seeds), len(todo), a.j))

    tmpdir = tempfile.mkdtemp(prefix="sweep_")
    # Каждый готовый прогон сразу дописывается в CSV — если перебор прервать, сделанное не пропадёт.
    new_file = not (a.resume and os.path.exists(csv_path))
    with open(csv_path, "a", newline="") as fcsv, cf.ThreadPoolExecutor(a.j) as ex:
        w = csv.writer(fcsv)
        if new_file:
            w.writerow(["map", "variant"] + list(BASE) + ["seed"] + KEYS)
        fut = {ex.submit(run_one, flight, maps[nm][0], maps[nm][1], maps[nm][2], seed, variants[i], tmpdir):
               (nm, i, seed) for nm, i, seed in todo}
        done = len(jobs) - len(todo)
        for f in cf.as_completed(fut):
            nm, i, seed = fut[f]
            r = res[(nm, i, seed)] = f.result()
            w.writerow([nm, vname(variants[i])] + [variants[i][k] for k in BASE] + [seed] +
                       ([round(r[x], 4) for x in KEYS] if r else ["fail"]))
            fcsv.flush()
            done += 1
            print("%d / %d" % (done, len(jobs)), flush=True)
    os.rmdir(tmpdir)

    def avg(nm, i):
        """Среднее по seed для снимка nm и варианта i (None — все прогоны не удались)."""
        rr = [res.get((nm, i, s)) for s in a.seeds]
        rr = [r for r in rr if r]
        return {x: sum(r[x] for r in rr) / len(rr) for x in KEYS} if rr else None

    A = {(nm, i): avg(nm, i) for nm in maps for i in range(len(variants))}
    short = {nm: re.sub(r"^1920x1080_", "", os.path.splitext(nm)[0]).replace("8192x4320_", "8k_") for nm in maps}
    if a.mode in ("grid", "auto"):
        md = os.path.join(logdir, "sweep_%s.md" % stamp)
        rep = grid_report if a.mode == "grid" else auto_report
        with open(md, "w") as f:
            f.write("\n".join(rep(a, flight, stamp, maps, short, variants, A)))
        print("saved: %s (+ .csv)" % md)
        return 0

    lines = ["# Перебор настроек поиска точек (%s), сценарий %s" % (stamp, a.scenario), "",
             "Ключи полёта: `%s`; скорость до %.0f px/с камеры, один круг (≤ %g с), seed %s." %
             (" ".join(flight), a.speed, a.max_dur, a.seeds),
             "База: %s. **fdw везде указан в значениях платы** (= 2 × стенд)." %
             ", ".join("%s %g" % (k, v * 2 if k == "fdw" else v) for k, v in BASE.items()), ""]

    # 1. Сводка: дрейф, % для каждого варианта на каждом снимке; лучший на снимке — жирным.
    lines += ["## Сводка: дрейф, % пути (меньше — лучше; жирный — лучший на снимке, «—» — прогон не удался)", "",
              "| вариант | " + " | ".join(short[nm] for nm in maps) + " | среднее | худший |",
              "|---|" + "---|" * (len(maps) + 2)]
    best = {}
    for nm in maps:
        ok = [i for i in range(len(variants)) if A[(nm, i)]]
        best[nm] = min(ok, key=lambda i: (-A[(nm, i)]["ok"], A[(nm, i)]["drift"])) if ok else None
    order = sorted(range(len(variants)), key=lambda i: sum(A[(nm, i)]["drift"] if A[(nm, i)] else 100 for nm in maps))
    for i in order:
        cells, ds = [], []
        for nm in maps:
            r = A[(nm, i)]
            if not r:
                cells.append("—"); ds.append(100); continue
            s = "%.3g" % r["drift"]
            cells.append("**%s**" % s if i == best[nm] else s)
            ds.append(r["drift"])
        lines.append("| %s | %s | %.3g | %.3g |" % (vname(variants[i]), " | ".join(cells), sum(ds) / len(ds), max(ds)))
    lines.append("")

    # 2. Доля OK и точки на кадр — для базы и лучшего на снимке.
    lines += ["## Поверхности: база против лучшего варианта", "",
              "| снимок | база: дрейф % / OK % / точек | лучший вариант | его дрейф % / OK % / точек |", "|---|---|---|---|"]
    for nm in maps:
        b, bi = A[(nm, 0)], best[nm]
        bb = A[(nm, bi)] if bi is not None else None
        fmt = lambda r: "%.3g / %.1f / %.0f" % (r["drift"], r["ok"], r["pts"]) if r else "—"
        lines.append("| %s | %s | %s | %s |" % (short[nm], fmt(b), vname(variants[bi]) if bi is not None else "—", fmt(bb)))
    lines.append("")

    # 3. Подробно по каждому снимку.
    lines += ["## Подробно", "",
              "Колонки: дрейф — ошибка в конце, % пути; OK — доля кадров с измерением; LOSTmax — самая длинная "
              "потеря, кадров; опорных — смен опорного кадра; точек / согл. / ячеек — в среднем на кадр; rms, px.", ""]
    for nm in maps:
        lines += ["### %s (круг %.1f с, прогон %.1f с)" % (nm, maps[nm][1], maps[nm][2]), "",
                  "| вариант | дрейф, % | OK, % | LOSTmax | опорных | точек | согл. | ячеек | rms |",
                  "|---|---|---|---|---|---|---|---|---|"]
        for i in range(len(variants)):
            r = A[(nm, i)]
            if not r:
                lines.append("| %s | — ||||||||" % vname(variants[i]))
                continue
            lines.append("| %s | %.3f | %.1f | %.0f | %.0f | %.0f | %.0f | %.1f | %.2f |" %
                         (vname(variants[i]), r["drift"], r["ok"], r["lost_max"], r["refs"], r["pts"], r["inl"],
                          r["cells"], r["rms"]))
        lines.append("")
    md = os.path.join(logdir, "sweep_%s.md" % stamp)
    with open(md, "w") as f:
        f.write("\n".join(lines))
    print("saved: %s (+ .csv)" % md)


if __name__ == "__main__":
    sys.exit(main())
