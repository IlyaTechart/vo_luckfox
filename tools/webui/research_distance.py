"""@file research_distance.py
@brief Сравнение длины GPS/POS и VO на общих секундных интервалах, без подгонки масштаба.
"""
import math
import numpy as np
from flight_timing import measurement_time, log_rows


def gps_samples(mav_path):
    """@brief Позиции с 3D фиксацией на шкале времени камеры, (с, широта, долгота)."""
    gps, fix, fix_t = [], 0, -math.inf
    for row in log_rows(mav_path):
        receive_t = float(row['t'])
        t = measurement_time(row)
        if row['msg'] == 'GPS':
            fix, fix_t = int(row['fix'] or 0), receive_t
        if row['msg'] == 'POS' and t is not None and fix >= 3 and 0 <= receive_t-fix_t < 2:
            try:
                lat, lon = float(row['lat']), float(row['lon'])
            except (ValueError, TypeError):
                continue
            if math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180:
                gps.append((t, lat, lon))
    return gps


def compare_distance(frames, mav_path):
    """@brief Посчитать длины на общей сетке 1 с по часам платы.
    @param frames результаты VO @param mav_path журнал контроллера
    @return словарь расстояний и покрытия; при отсутствии данных — причина.
    """
    unavailable = {'available': False, 'reason': 'Нет общего участка с GPS и высотой VO'}
    if len(frames) < 2 or not mav_path.is_file():
        return unavailable
    gps = gps_samples(mav_path)
    if len(gps) < 2:
        return unavailable
    g = np.array(gps)
    # Оба журнала обязаны идти вперёд: дубли/перезапуск часов нельзя молча интерполировать.
    vt = np.array([r['t'] for r in frames], dtype=float)
    vo = np.array([[r.get('x_m'), r.get('y_m')] for r in frames], dtype=float)
    if np.any(np.diff(g[:, 0]) <= 0) or np.any(np.diff(vt) <= 0):
        return {'available': False, 'reason': 'Немонотонные временные метки'}
    xy = (g[:, 1:3]-g[0, 1:3])*math.pi/180*6378137
    xy[:, 1] *= math.cos(math.radians(g[0, 1]))
    start, end = vt[0], vt[-1]
    grid = np.append(np.arange(start, end, 1.), end)
    if len(grid) < 2:
        return unavailable
    distances = [0., 0.]
    coverage = 0.
    segments = 0
    for a, b in zip(grid[:-1], grid[1:]):
        if b-a < 1e-6:
            continue
        values = []
        for t, coords in ((g[:, 0], xy), (vt, vo)):
            lo = max(0, np.searchsorted(t, a, side='right')-1)
            hi = min(len(t)-1, np.searchsorted(t, b, side='left'))
            # Отбрасываем весь интервал с пропуском, включая неизвестную высоту внутри него.
            if a < t[0] or b > t[-1] or np.any(np.diff(t[lo:hi+1]) > .5) or not np.isfinite(coords[lo:hi+1]).all():
                break
            endpoints = np.array([np.interp([a, b], t, coords[:, k]) for k in range(2)])
            values.append(float(np.linalg.norm(endpoints[:, 1]-endpoints[:, 0])))
        if len(values) == 2:
            distances = [x+y for x, y in zip(distances, values)]
            coverage += b-a
            segments += 1
    if not segments:
        return unavailable
    gps_m, vo_m = distances
    return {'available': True, 'gps_m': gps_m, 'vo_m': vo_m,
            'difference_m': vo_m-gps_m, 'absolute_m': abs(vo_m-gps_m),
            'difference_pct': 100*(vo_m-gps_m)/gps_m if gps_m >= 1 else None,
            'coverage_s': coverage, 'duration_s': float(end-start),
            'coverage_pct': 100*coverage/(end-start)}
