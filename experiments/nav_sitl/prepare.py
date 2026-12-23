"""@file prepare.py
@brief Подготовка пяти записей для проверки VO с SITL. Вызов prepare(key, out).
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]  ##< Рабочая копия.
BASE = ROOT / "video" / "flights"  ##< Архив доступен только для чтения.
FLIGHTS = {  ##< Имена по журналам полётов, короткие номера 023 повторяются.
    "022": "2026-12-03_15-41-11__022_0101_1200",
    "023": "2026-12-03_15-58-48__023_0101_1200",
    "04": "2026-12-04_15-59-01__003_0101_1201",
    "10": "2026-12-10_17-16-13__003_0101_1200",
    "16": "2026-12-16_16-37-45__023_0101_1200",
}
sys.path.insert(0, str(ROOT / "tools" / "webui"))
from flight_timing import interpolate, log_rows, measurement_time, recorded_frames
sys.path.pop(0)


def _hash(path):
    """@brief SHA-256 без загрузки видео в память. @param path Вход. @return Хеш."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _save(out, name, columns, rows):
    """@brief Сохранить числовую таблицу. @param out Каталог. @param name Имя.
    @param columns Заголовок. @param rows Строки. @return Число строк и диагностика времени.
    """
    it = columns.split(",").index("t")
    ts = np.array([row[it] for row in rows])
    # Пакеты дальномера иногда приняты одновременно. Их порядок задаёт seq.
    gaps = np.diff(ts)
    if len(ts) < 2 or not np.isfinite(ts).all() or np.any(gaps < 0) or (name != "laser" and np.any(gaps == 0)):
        raise ValueError(f"{name}: нарушен порядок времени")
    path = out / (name + ".csv")
    if path.is_symlink():
        raise ValueError(path)
    with path.open("w", newline="") as f:
        f.write(columns + "\n")
        csv.writer(f, lineterminator="\n").writerows(rows)
    return dict(count=len(ts), begin=float(ts[0]), end=float(ts[-1]),
                max_gap=float(np.max(np.diff(ts))))


def _camera(p, frames, t0, h0):
    """@brief Углы и высота контрольного повтора на метках экспозиций.
    @param p Полёт. @param frames Связанный видеоиндекс. @param t0 Начало.
    @param h0 Высота установки. @return Таблица и интервал движения HUD.
    """
    att, pos, active = [], [], []
    for r in log_rows(p / "mav.csv"):
        if r["msg"] == "HUD" and float(r["groundspeed"]) >= 1:
            active.append(float(r["t"]) - t0)
        t = measurement_time(r)
        if t is None:
            continue
        if r["msg"] == "ATT":
            att.append((t, int(r["sync_epoch"]), [float(r[f"{k}_deg"]) for k in ("roll", "pitch", "yaw")]))
        if r["msg"] == "POS":
            pos.append((t, int(r["sync_epoch"]), [float(r["alt_rel_m"])]))
    att.sort()
    pos.sort()
    # Для контроля берём только точную входную высоту с h0. В frames.csv она
    # округлена до сантиметра. Координаты и приращения архивного VO не читаем.
    heights = {r["frame"]: float(r["frame_fc_m"]) for r in log_rows(p / "track.csv")}
    result = []
    for r in frames:
        t = int(r["capture_ns"]) * 1e-9
        if "sync_valid" in r:
            angles = [float(r[f"{k}_deg"] or "nan") for k in ("roll", "pitch", "yaw")]
            age = float(r["mav_age_ms"] or "nan") - float(r["ms_vo"])
            if r["sync_valid"] != "1" and not 0 <= age < 200:
                angles = None
            altitude = float(r["alt_rel_m"] or "nan")
        else:
            # Иногда индекс кодера содержит экспозицию, пропущенную бортовым VO.
            angles = interpolate(att, t, .2, angular=True)
            altitude = (interpolate(pos, t, .5) or [math.nan])[0]
        fc_m = heights.get(r["frame"], max(.1, altitude + h0) if math.isfinite(altitude) else math.nan)
        result.append((int(r["frame"]), round(t - t0, 9),
                       *map(math.radians, angles or [math.nan] * 3), fc_m,
                       int(r.get("sync_epoch", att[0][1]))))
    return result, (active[0], active[-1])


def prepare(key: str, out: Path):
    """@brief Построить таблицы для симуляции и контрольного повтора.
    @param key Ключ FLIGHTS. @param out Каталог прогона. @return Манифест входов.
    """
    p = BASE / FLIGHTS[key]
    out = Path(out).resolve()
    if out.is_relative_to(BASE.resolve()):
        raise ValueError("Запись в архив запрещена")
    out.mkdir(parents=True, exist_ok=True)
    cfg = dict(line.split("#")[0].split()[:2] for line in (p / "vo.cfg").read_text().splitlines()
               if len(line.split("#")[0].split()) >= 2)
    h0 = float(cfg.get("-track-h0", ".3"))
    frames = recorded_frames(p, list(log_rows(p / "frames.csv")), index_tail=True)
    t0 = int(frames[0]["capture_ns"]) * 1e-9
    sync = [r for r in frames if r.get("sync_valid") == "1"]
    if len({r["sync_epoch"] for r in sync}) != 1:
        raise ValueError("Требуется одна подтверждённая эпоха TIMESYNC")
    boot = np.array([float(r["fc_boot_s"]) for r in sync])
    offset = np.array([float(r["sync_offset_s"]) for r in sync])
    if not np.all(np.diff(boot) > 0):
        raise ValueError("Нарушена шкала boot")
    def video(t):
        """@brief Шкала контроллера → камера. @param t Секунды boot. @return Секунды видео."""
        return round(t - float(np.interp(t, boot, offset)) - t0, 9)

    camera, active = _camera(p, frames, t0, h0)
    laser = [(round(int(r["mono_ns"]) * 1e-9 - t0, 9), int(r["mm"]), int(r["session"]), int(r["seq"]))
             for r in log_rows(p / "range.csv") if r["result"] in ("ok", "no_value") and r["ipc_sent"] == "1"]
    if key == "16":
        source = p / "imu.csv"
        imu = [(video(int(r["boot_ms"]) * .001), *[float(r[k]) for k in
                ("gx_rad_s", "gy_rad_s", "gz_rad_s", "ax_m_s2", "ay_m_s2", "az_m_s2")])
               for r in log_rows(source)]
    else:
        fc = ROOT / "desktop/logs/fc_20261203" / p.name if key in ("022", "023") else p
        source = fc / "flight_controller/imu.csv"
        imu = [(float(r["video_s"]), *[float(r[k]) for k in
                ("gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s", "acc_x_m_s2", "acc_y_m_s2", "acc_z_m_s2")])
               for r in log_rows(source) if r["imu_instance"] == "0" and r["gyro_healthy"] == r["acc_healthy"] == "1"]
    # Время приёма пачки GPS искажает скорость. Берём время измерения на шкале ФК.
    gps, duplicates = [], 0
    for r in log_rows(p / "gps_track.csv"):
        if int(r["fix"]) < 3 or r["source_clock"] != "boot":
            continue
        t = video(int(r["source_us"]) * 1e-6)
        if gps and t == gps[-1][0]:
            duplicates += 1
            continue
        lat, lon = float(r["lat"]), float(r["lon"])
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError("Координаты GPS вне диапазона")
        if not gps:
            origin = [lat, lon, float(r["alt_msl_m"])]
        gps.append((t, math.radians(lat - origin[0]) * 6378137.,
                    math.radians(lon - origin[1]) * 6378137. * math.cos(math.radians(origin[0]))))

    coverage = {}
    coverage["camera"] = _save(out, "camera", "frame,t,roll,pitch,yaw,fc_m,epoch", camera)
    coverage["laser"] = _save(out, "laser", "t,mm,session,seq", laser)
    coverage["gyro"] = _save(out, "gyro", "t,y,z", [(r[0], r[2], r[3]) for r in imu])
    coverage["imu"] = _save(out, "imu", "t,gx,gy,gz,ax,ay,az", imu)
    coverage["gps"] = _save(out, "gps", "t,n,e", gps)
    full = {"10": (208., 638.), "16": (180., 754.288)}.get(key, active)
    start = max(full[0], *(d["begin"] for d in coverage.values()))
    end = min(full[1], *(d["end"] for d in coverage.values()))
    if end <= start:
        raise ValueError("Нет общего участка")
    inputs = [p / f for f in ("video.h265", "video_index.csv", "frames.csv", "track.csv", "range.csv",
                              "vo.cfg", "mav.csv", "gps_track.csv")] + [source]
    info = dict(key=key, flight=str(p), start=start, end=end, full=list(full), origin=origin,
                h0=h0, t0=t0, coverage=coverage, gps_duplicates=duplicates,
                gps_role="Опорный маршрут модели и внешнее сравнение. GPS не подаётся в VO.",
                sha256={str(k.relative_to(ROOT)): _hash(k) for k in inputs})
    path = out / "inputs.json"
    if path.is_symlink():
        raise ValueError(path)
    path.write_text(json.dumps(info, ensure_ascii=False, indent=2, allow_nan=False))
    return info
