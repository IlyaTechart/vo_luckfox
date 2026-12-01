#!/usr/bin/env python3
"""
@file explore.py
@brief Исследование «случайными сочетаниями»: как условия (помехи) и настройки (поиск точек, трекер) влияют на
       дрейф. Каждый прогон vo_desktop берёт СЛУЧАЙНЫЕ значения всех меняющихся параметров в заданных пределах.

Зачем так: перебрать «все сочетания со всеми» нельзя — 10 параметров по 3 значения это 59 000 прогонов на снимок.
Случайные сочетания при бюджете в несколько сотен прогонов показывают и влияние каждого параметра, и их
совместное действие (смаз + шум + низкий feig). Графики строит веб-интерфейс (вкладка «Переборы» → «Графики»).

Задание — JSON (его пишет веб-интерфейс):
  {"maps": ["1920x1080_forest.jpg", ...],      снимки из папки imagenes (прогоны делятся между ними поровну)
   "budget": 300,                             сколько прогонов
   "max_dur": 150,                            прогон — один круг «восьмёрки», но не дольше, с
   "sample_seed": 1,                          от него зависят случайные значения (одинаковый — те же прогоны)
   "where": "pc" | "board",                   кто считает трекер: ПК (параллельно) или плата по USB (по одному)
   "gui": true,                               (только плата) показывать окна OpenCV каждого прогона на ПК
   "twin_of": "explore_…",                    (необязательно) это повтор другого исследования — для сравнения ПК и платы
   "fixed":   {"--fov": "60", ...},           постоянные ключи vo_desktop
   "dynamic": {"--blur": {"min": 0, "max": 0.6}, "--feig": {"min": 2e-5, "max": 2e-4, "log": true},
               "--min-keep": {"min": 30, "max": 80, "int": true}, "--auto-tune": {"choices": ["0", "1"]}, ...}}
  Особый ключ "speed" (px/с камеры, в fixed или dynamic) — наибольшая скорость полёта: под неё подбирается --period.
  --seed (помехи) у каждого прогона свой, случайный.

Результат — JSON Lines (по строке на прогон, дописывается сразу — прерванное можно продолжить с --resume):
  {"i", "map", "params": {ключ: значение меняющихся}, "seed", "period", "dur", "ok": OK %, "rmse": средняя ошибка
   % пути, "maxe", "final", "drift", "trk": мс/кадр, "pts", "inl", "lost", "refs",
   "series": {"t": [...], "err": [ошибка, px], "len": [пройдено, px]}}  — или {"i", "map", "fail": "причина"}.

Плата ("where": "board"): прогоны строго по одному (на плате — один vo_synth, как в полёте). vo_synth копируется на
плату один раз, а на каждый прогон запускается заново по ssh (чистое состояние трекера); кадры рисует ПК
(vo_desktop --board 172.32.0.93), плата считает трекер на RVE. Прогон ≈ длительность полёта (~33 кадра/с).
Одинаковые sample_seed, снимки и бюджет дают те же прогоны — повтор на ПК («twin_of») сравнивается прогон в прогон.

Запуск: python3 desktop/explore.py ЗАДАНИЕ.json [--out РЕЗУЛЬТАТ.jsonl] [-j 14] [--resume]
"""
import argparse, concurrent.futures as cf, csv, json, math, os, random, re, subprocess, sys, tempfile, threading, time

HERE = os.path.dirname(os.path.abspath(__file__))           # .../desktop
EXE = os.path.join(HERE, "build", "vo_desktop")
MAP_DIR = "/mnt/c/Users/q/Desktop/Visual Odometry/imagenes"
SERIES_MAX = 120        # точек на кривой «ошибка от времени» (прореживание)
BOARD_IP = "172.32.0.93"            # плата по USB-сети
BOARD_SSH = "luckfox-usb"           # ssh-имя платы по USB
BOARD_DIR = "/userdata/synth"       # где на плате лежит vo_synth
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", BOARD_SSH]


def board_prepare():
    """
    @brief Плата: свежий vo_synth в BOARD_DIR, старые остановить. Один раз на исследование.
    @return None — готово, иначе текст ошибки
    """
    exe = os.path.join(HERE, "..", "build", "vo_synth")
    if not os.path.exists(exe):
        return "no build/vo_synth: BUILD_TYPE=Release ./scripts/build.sh"
    r = subprocess.run(SSH + ["mkdir -p %s; killall -q vo_synth; true" % BOARD_DIR], capture_output=True, text=True)
    if r.returncode:
        return "board is not reachable over USB: " + r.stderr.strip()
    r = subprocess.run(["scp", "-q", "-o", "BatchMode=yes", exe, "%s:%s/" % (BOARD_SSH, BOARD_DIR)],
                       capture_output=True, text=True)
    return ("scp failed: " + r.stderr.strip()) if r.returncode else None


def sample(spec, rng):
    """
    @brief Случайное значение одного меняющегося параметра.
    @param spec {"min", "max", "log"?, "int"?} или {"choices": [...]}
    @return строка значения для командной строки
    """
    if "choices" in spec:
        return str(rng.choice(spec["choices"]))
    lo, hi = float(spec["min"]), float(spec["max"])
    if spec.get("log") and lo > 0 and hi > 0:
        v = math.exp(rng.uniform(math.log(lo), math.log(hi)))      # равномерно «по порядку величины»
    else:
        v = rng.uniform(lo, hi)
    if spec.get("int"):
        return str(int(round(v)))
    return "%.4g" % v


def keys_list(d):
    """@brief {ключ: значение} → ["ключ", "значение", ...] (без особого ключа speed)."""
    out = []
    for k, v in d.items():
        if k != "speed":
            out += [k, str(v)]
    return out


def run_one(task, map_path, params, seed, max_dur, tmpdir):
    """
    @brief Один прогон: подобрать период под скорость, пролететь, собрать итог и кривую ошибки.
    @param task   задание (fixed, where)
    @param params значения меняющихся параметров этого прогона
    @return словарь результата (или с ключом "fail")
    """
    board = task.get("where") == "board"
    keys = dict(task["fixed"])
    keys.update(params)
    speed = float(keys.get("speed", 320))
    base = [EXE, map_path] + keys_list(keys) + ["--nogui", "1", "--nolog", "1", "--seed", str(seed)]
    # 1. Скорость при --period 60 → период для нужной скорости (скорость обратно пропорциональна периоду).
    pr = subprocess.run(base + ["--period", "60", "--dur", "0.2"], capture_output=True, text=True)
    m = re.search(r"max speed ([\d.]+) px/s", pr.stdout)
    if not m:
        msg = (pr.stderr.strip() or pr.stdout.strip() or "?").splitlines()[-1]
        return {"fail": msg[:200]}
    period = 60.0 * float(m.group(1)) / speed
    dur = min(period, max_dur)
    # 2. Сам прогон.
    fd, csv_path = tempfile.mkstemp(suffix=".csv", dir=tmpdir)
    os.close(fd)
    cmd = base + ["--period", "%.2f" % period, "--dur", "%.2f" % dur, "--csv", csv_path]
    srv = None
    if board:
        # Трекер — на плате: свежий vo_synth на этот прогон (vo_desktop сам дождётся, пока он начнёт слушать).
        srv = subprocess.Popen(SSH + ["cd %s && ./vo_synth --listen 9000" % BOARD_DIR],
                               stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
        cmd += ["--board", BOARD_IP]
        if task.get("gui"):
            cmd += ["--nogui", "0"]     # окна OpenCV (кадр с точками, путь) — смотреть прогон; последний ключ побеждает
    pr = subprocess.run(cmd, capture_output=True, text=True)
    out = pr.stdout
    if srv:
        try:
            berr = srv.communicate(timeout=10)[1]
        except subprocess.TimeoutExpired:          # vo_desktop не дошёл до платы — vo_synth всё ещё ждёт
            subprocess.run(SSH + ["killall -q vo_synth; true"])
            try:
                berr = srv.communicate(timeout=5)[1]
            except subprocess.TimeoutExpired:      # ssh-сессия иногда не закрывается и без vo_synth — не ждать вечно
                srv.kill()
                berr = srv.communicate()[1]
        if "summary" not in out:
            tail = [l for l in (pr.stderr + berr).splitlines() if l.strip()]
            os.remove(csv_path)
            return {"fail": "board: " + (tail[-1] if tail else "no summary")[:200]}
    r = {"period": round(period, 2), "dur": round(dur, 2)}
    pats = {"ok": r"OK ([\d.]+) %", "lost": r"LOST (\d+)", "refs": r"reference frames (\d+)",
            "len": r"path length (\d+) px", "maxpx": r"max ([\d.]+) px, rms", "rmspx": r"rms ([\d.]+) px\n",
            "final": r"final [\d.]+ px = ([\d.]+) %", "trk": r"tracker time per frame: ([\d.]+) ms",
            "drift": r"verdict: drift ([\d.]+) %"}
    for k, p in pats.items():
        mm = re.search(p, out)
        if mm:
            r[k] = float(mm.group(1))
    if "len" not in r or "rmspx" not in r:
        os.remove(csv_path)
        return {"fail": "no summary: " + (out.strip().splitlines() or ["?"])[-1][:200]}
    L = max(r["len"], 1.0)
    r["rmse"], r["maxe"] = 100 * r.pop("rmspx") / L, 100 * r.pop("maxpx", 0) / L
    # 3. Кривая «ошибка от времени» и средние по кадрам — из CSV.
    t, err, ln = [], [], []
    pts = inl = n = 0
    length, px, py = 0.0, None, None
    with open(csv_path) as f:
        for row in csv.DictReader(f):
            x, y = float(row["true_x"]), float(row["true_y"])
            if px is not None:
                length += math.hypot(x - px, y - py)
            px, py = x, y
            t.append(float(row["t"])); err.append(float(row["err_px"])); ln.append(length)
            pts += int(row["points"]); inl += int(row["inliers"]); n += 1
    os.remove(csv_path)
    step = max(1, len(t) // SERIES_MAX)
    idx = list(range(0, len(t), step)) + ([len(t) - 1] if t and (len(t) - 1) % step else [])
    r["series"] = {"t": [round(t[i], 2) for i in idx], "err": [round(err[i], 2) for i in idx],
                   "len": [round(ln[i], 1) for i in idx]}
    r["pts"], r["inl"] = round(pts / max(n, 1), 1), round(inl / max(n, 1), 1)
    return r


def main():
    ap = argparse.ArgumentParser(description="random-combination exploration of conditions and settings")
    ap.add_argument("task")
    ap.add_argument("--out", help="results .jsonl (default: next to the task file)")
    ap.add_argument("-j", type=int, default=14)
    ap.add_argument("--resume", action="store_true", help="skip runs already in the results file")
    a = ap.parse_args()
    task = json.load(open(a.task, encoding="utf-8"))
    out = a.out or re.sub(r"\.json$", "", a.task) + ".jsonl"
    maps = [m for m in task["maps"] if os.path.exists(os.path.join(MAP_DIR, m))]
    if not maps:
        print("no snapshots"); return 1
    budget = int(task.get("budget", 100))
    max_dur = float(task.get("max_dur", 150))
    rng0 = int(task.get("sample_seed", 1))
    board = task.get("where") == "board"
    if board:
        a.j = 1                         # на плате — один vo_synth, как в полёте
        err = board_prepare()
        if err:
            print("board: " + err, flush=True)
            return 1

    done = set()
    if a.resume and os.path.exists(out):
        for line in open(out, encoding="utf-8"):
            try:
                done.add(json.loads(line)["i"])
            except Exception:
                pass
    # Задания на все прогоны сразу (значения зависят только от номера прогона — продолжение даёт те же).
    jobs = []
    for i in range(budget):
        rng = random.Random(rng0 * 1000003 + i)
        params = {k: sample(s, rng) for k, s in task.get("dynamic", {}).items()}
        jobs.append((i, maps[i % len(maps)], params, rng.randint(1, 999999)))
    todo = [j for j in jobs if j[0] not in done]
    print("%d runs (%d maps, %d dynamic parameters), %d to do, %s" %
          (budget, len(maps), len(task.get("dynamic", {})), len(todo),
           "tracker on the board, one run at a time" if board else "%d in parallel on the PC" % a.j), flush=True)
    tmpdir = tempfile.mkdtemp(prefix="explore_")
    lock = threading.Lock()
    count = budget - len(todo)
    with open(out, "a", encoding="utf-8") as fo, cf.ThreadPoolExecutor(a.j) as ex:
        fut = {ex.submit(run_one, task, os.path.join(MAP_DIR, m), p, s, max_dur, tmpdir): (i, m, p, s)
               for i, m, p, s in todo}
        for f in cf.as_completed(fut):
            i, m, p, s = fut[f]
            try:
                r = f.result()
            except Exception as e:
                r = {"fail": str(e)[:200]}
            rec = {"i": i, "map": m, "params": p, "seed": s}
            rec.update(r)
            with lock:
                fo.write(json.dumps(rec, ensure_ascii=False) + "\n")
                fo.flush()
                count += 1
                if "fail" in r:
                    print("run %d (%s): FAILED: %s" % (i, m, r["fail"]), flush=True)
                print("%d / %d" % (count, budget), flush=True)
    os.rmdir(tmpdir)
    print("saved: %s" % out, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
