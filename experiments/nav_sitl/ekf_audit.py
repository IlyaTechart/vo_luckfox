"""@file ekf_audit.py
@brief Проверка скорости VO в готовом журнале SITL 4.5.4 с одним ядром EKF3.
Запуск из nav_sitl через python ekf_audit.py runs/slow/16/return.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from pymavlink import mavutil


def summarize(viso, xkfd, begin, end, low, high):
    """@brief Оценить согласованность по записям в полуинтервале времени видео.
    @param viso Строки времени и уверенности. @param xkfd Время, три невязки и три дисперсии.
    @param begin Начало в секундах. @param end Конец в секундах.
    @param low Нижняя оценка шума скорости. @param high Верхняя оценка в м/с.
    @return Счётчики и статистика, без интерполяции отсутствующих измерений.
    """
    v = np.asarray(viso, dtype=float).reshape(-1, 2)
    d = np.asarray(xkfd, dtype=float).reshape(-1, 7)
    v = v[(v[:, 0] >= begin) & (v[:, 0] < end)]
    d = d[(d[:, 0] >= begin) & (d[:, 0] < end)]
    sigma = low + (high - low) * (1 - v[:, 1] / 100)
    # Нулевые дисперсии возможны до первой обработки одометрии.
    usable = np.isfinite(d).all(axis=1) & (d[:, 4:] > 0).all(axis=1)
    rows = d[usable]
    # В FuseBodyVel проверяется каждая ось. По логу видно прохождение порога,
    # но нельзя подтвердить последующее обновление ковариации для каждой оси.
    outside = rows[:, 1:4] ** 2 >= 25 * rows[:, 4:]
    return dict(start=begin, end=end, viso=len(v), xkfd=len(d), usable=len(rows),
                max_viso_gap_s=float(np.diff(np.r_[begin, v[:, 0], end]).max()),
                sigma_median_mps=float(np.median(sigma)) if len(v) else None,
                outside_xyz=outside.sum(axis=0).tolist(),
                outside_all=int(outside.all(axis=1).sum()))


def audit(folder):
    """@brief Разобрать каждый интервал SRC3 и пять секунд до каждого срыва.
    @param folder Завершённый прогон. @return Сводка по фактическим границам из XKFS.
    """
    params = json.loads((folder / 'params_actual.json').read_text())['readback']
    metrics = json.loads((folder / 'metrics.json').read_text())
    if params['EK3_IMU_MASK'] != 1 or params['EK3_SRC3_VELXY'] != 6:
        raise ValueError('Ожидается одно ядро EKF3 IMU0 и внешняя скорость в SRC3')
    low, high = (params['EK3_VIS_VERR_' + k] for k in ('MIN', 'MAX'))
    t, us = np.loadtxt(folder / 'clock.csv', delimiter=',', skiprows=1, ndmin=2).T
    if (len(t) < 2 or not np.isfinite([t, us]).all() or
            np.any(np.diff(us) <= 0) or np.any(np.diff(t) <= 0)):
        raise ValueError('Нарушена шкала времени стенда')
    viso, xkfd, stops, warnings = [], [], [], []
    logs = sorted((folder / 'logs').glob('*.BIN'))
    if len(logs) != 1:
        raise ValueError('Нужен один непрерывный журнал SITL')
    log = mavutil.mavlink_connection(str(logs[0]))
    try:
        while (p := log.recv_match(type=['VISO', 'XKFD', 'MSG'])) is not None:
            if not us[0] <= p.TimeUS <= us[-1]:
                continue
            ts = float(np.interp(p.TimeUS, us, t))
            if p.get_type() == 'VISO':
                viso.append((ts, p.conf))
            elif p.get_type() == 'XKFD':
                if p.C != 0:
                    raise ValueError('В журнале несколько ядер')
                xkfd.append((ts, p.IX, p.IY, p.IZ, p.IVX, p.IVY, p.IVZ))
            elif 'stopped aiding' in p.Message:
                stops.append(ts)
            elif 'EKF variance' in p.Message:
                warnings.append(ts)
    finally:
        log.close()
    phases = []
    for phase in metrics['phases']:
        if phase['source'] != 'SRC3':
            continue
        a, b = phase['start'], phase['end']
        stats = summarize(viso, xkfd, a, b, low, high)
        stats['before_stop'] = [summarize(viso, xkfd, max(a, s - 5), s, low, high)
                                for s in stops if a <= s < b]
        phases.append(stats)
    return dict(run=str(folder), sigma_min_mps=low, sigma_max_mps=high,
                stops=stops, variance=warnings, phases=phases)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    print(json.dumps([audit(f) for f in parser.parse_args().folders], indent=2, allow_nan=False))
