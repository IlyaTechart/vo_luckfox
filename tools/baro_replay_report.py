#!/usr/bin/env python3
"""@file baro_replay_report.py
@brief Перемасштабировать сохранённые шаги орто-ФК полёта 003 по DataFlash BARO.
Запуск из корня: tools/webui/.venv/bin/python tools/baro_replay_report.py каталог_полёта каталог_повтора_ПК каталог_отчёта
"""
import argparse
import csv
import json
import re
from collections import deque
from pathlib import Path

import numpy as np
from pymavlink import DFReader

from inertial_segments import full_attitude, gps_step_error, stamp
from track_compare import write_report


def read_rows(path):
    """@brief Прочитать таблицу полёта. @param path Файл CSV. @return Строки без комментариев."""
    with path.open() as stream:
        return list(csv.DictReader(line for line in stream if not line.startswith('#')))


def barometer(flight):
    """@brief Привязать BARO первого датчика к экспозициям. @param flight Каталог полёта. @return Время и высота."""
    folder = flight / 'flight_controller'
    sync = read_rows(folder / 'imu.csv')
    fc = np.array([int(r['fc_time_us']) for r in sync])
    video = np.array([float(r['video_s']) for r in sync])
    binary, = folder.glob('*.BIN')
    log = DFReader.DFReader_binary(str(binary))
    samples = []
    while (m := log.recv_match(type='BARO')) is not None:
        if m.I == 0 and m.Health and fc[0] <= m.TimeUS <= fc[-1]:
            samples.append((m.TimeUS, m.Alt))
    times, heights = np.asarray(samples).T
    assert np.all(np.diff(fc) > 0) and np.all(np.diff(video) > 0)
    times = np.interp(times, fc, video)
    assert np.all(np.diff(times) > 0) and np.max(np.diff(times)) < .25 and np.isfinite(heights).all()
    return times, heights


def step_lengths(motion, measured, lost, initialized):
    """@brief Повторить прибавку пути при LOST. @param motion Вектор шага. @param measured Маска измерений.
    @param lost Маска потерь. @param initialized Новые опоры. @return Накопленный путь в метрах.
    """
    history = deque(maxlen=10)
    lengths = abs(motion)
    for i in range(len(lengths)):
        if initialized[i]:
            history.clear()
        elif lost[i]:
            good = [x for x in history if x is not None]
            if good:
                lengths[i] = np.mean(good)
        history.append(abs(motion[i]) if measured[i] else None)
    return np.cumsum(lengths)


def rms(t, pos, gt, gps, a, b):
    """@brief Интегрировать квадрат ошибки линейных треков. @param t,pos,gt,gps Время и координаты.
    @param a,b Границы интервала. @return Среднеквадратическая ошибка в метрах.
    """
    knots = np.unique(np.r_[a, t[(t>a)&(t<b)], gt[(gt>a)&(gt<b)], b])
    d = np.interp(knots, t, pos) - np.interp(knots, gt, gps)
    mean_sq = (abs(d[:-1])**2 + abs(d[1:])**2 + (d[:-1].conj()*d[1:]).real)/3
    return np.sqrt(np.dot(np.diff(knots), mean_sq)/(b-a))


def main(flight, replay, out):
    """@brief Построить отчёт без подбора по GPS. @param flight,replay,out Каталоги полёта, ПК и результата."""
    text = (flight/'board_replay_compare.html').read_text()
    data = json.JSONDecoder().raw_decode(text.split('const D = ', 1)[1])[0]
    t = np.array(data['t'])
    assert np.max(abs(t-data['video'])) < .0011
    old = np.array(data['rx']) + 1j*np.array(data['ry'])
    delta = np.diff(old, prepend=old[0])
    old_h = np.asarray(data['h'])
    metric = read_rows(replay/'metric.csv')
    obs = read_rows(replay/'observations.csv')
    assert all((r['frame'], r['t']) == (m['frame'], m['t']) for r, m in zip(obs, metric, strict=True))
    with (flight/'frames.csv').open() as stream:
        origin = float(next(csv.DictReader(stream))['t'])
    clock = np.array([float(r['t']) - origin for r in obs])
    idx = np.searchsorted(clock, t - 1e-7)
    assert np.allclose(clock[idx[1:-1]], t[1:-1], rtol=0, atol=1e-6)
    fraction = np.minimum(1., np.diff(t, prepend=t[0]) / (clock[idx]-clock[idx-1]))
    lost = np.array(data['mode']) == 'LOST'
    assert np.array_equal(lost[1:-1], [metric[i]['mode']=='2' for i in idx[1:-1]])
    measured = np.array([metric[i]['reason'] in ('laser_confirmed','laser_rejected','laser_unavailable','end_of_stream')
                         for i in idx]) & ~lost
    init = np.array([obs[i]['initialized']=='1' for i in idx])
    cfg = dict(line.split('#')[0].split() for line in (flight/'vo.cfg').read_text().splitlines()
               if line.split('#')[0].strip())
    # При исходной высоте ноль пиксели нельзя восстановить из метров. Берём только такие шаги из повтора ПК.
    px = np.array([complex(float(r['net_x']),float(r['net_y'])) for r in obs])
    norm = (px[idx]-px[idx-1])*fraction / [float(obs[i]['focal']) for i in idx]
    norm[~measured] = 0
    # Угол из исходного отчёта уже применён к бортовым координатам.
    match = re.search(r'Поворот осей ([-+0-9.,]+)°', text)
    if not match:
        raise ValueError('В бортовом отчёте отсутствует поворот осей')
    rot = np.exp(1j*np.deg2rad(float(match[1].replace(',', '.'))))
    proxy = (old_h==0) & measured
    unit = np.divide(delta, old_h, out=np.zeros_like(delta), where=old_h>0)
    unit[proxy] = norm[proxy]*rot
    baseline_dist = step_lengths(delta, measured, lost, init)
    if max(abs(baseline_dist-data['vdist'])) > .02:
        raise ValueError('Не воспроизведён исходный бортовой путь')

    bt, alt = barometer(flight)
    zero = np.median(alt[bt <= bt[0]+2])
    height = np.maximum(.1, alt-zero+float(cfg['-track-h0']))
    # На масштабе шага используем высоту в середине интервала экспозиций.
    mid = (t + np.r_[t[0], t[:-1]])/2
    covered = (mid>=bt[0]) & (mid<=bt[-1])
    track = {r['frame']: float(r['fc_interval_m']) for r in read_rows(flight/'track.csv')}
    h = np.array([track.get(obs[i]['frame'], np.nan) for i in idx])
    h[covered] = np.interp(mid[covered], bt, height)
    # Последняя точка отчёта — доля следующего кадра за границей исходного track.csv.
    if np.isnan(h[-1]):
        assert t[-1]-t[-2] < .001 and clock[idx[-1]]-clock[idx[-2]] < .05
        h[-1] = h[-2]
    assert np.isfinite(h).all()
    motion = unit*h
    pos = np.cumsum(motion)
    dist = step_lengths(motion, measured, lost, init)
    gps = np.array(data['px'])+1j*np.array(data['py'])
    gt = np.asarray(data['gt'])
    gps_native = np.array(data['gx'])+1j*np.array(data['gy'])
    inside = (gt>t[0]) & (gt<t[-1])
    gt = np.r_[t[0], gt[inside], t[-1]]
    gps_native = np.r_[gps[0], gps_native[inside], gps[-1]]
    assert abs(rms(t,old,gt,gps_native,t[0],t[-1])-data['rmse']) < .001
    out.mkdir(exist_ok=True, parents=True)
    print('BARO:',len(bt),bt[0],bt[-1], 'zero',zero,'max gap',np.diff(bt).max())
    print('Zero-height reconstruction:',sum(proxy),'steps, total m',sum(abs(motion[proxy])))
    for a,b in [(t[0],t[-1]),(bt[0],bt[-1])]:
        for name,z,length in [('JC02',old,data['vdist']),('BARO',pos,dist)]:
            start = np.interp(a,t,z) if a!=t[0] else 0
            gps_start = np.interp(a,gt,gps_native) if a!=t[0] else 0
            gps_path, vo_path = [np.diff(np.interp([a,b],t,series))[0] for series in (data['gdist'],length)]
            print(stamp(a),stamp(b),name,'GPS/VO/RMSE/end:',gps_path,vo_path,
                  rms(t,z-start,gt,gps_native-gps_start,a,b),
                  abs(np.interp(b,t,z)-start-(np.interp(b,gt,gps_native)-gps_start)))
    err = abs(pos-gps)
    scale = np.vdot(pos,gps).real / np.vdot(pos,pos).real
    data.update(rx=pos.real.tolist(),ry=pos.imag.tolist(),vdist=dist.tolist(),h=h.tolist(),
                sx=(pos.real*scale).tolist(),sy=(pos.imag*scale).tolist(),diff=(dist-data['gdist']).tolist(),
                err1=err.tolist(),err2=abs(pos*scale-gps).tolist(),rmse=rms(t,pos,gt,gps_native,t[0],t[-1]))
    data['gpsSteps'] = gps_step_error(data)
    data['attitude'] = full_attitude(flight,t)
    note = (f'Высота по DataFlash BARO с {stamp(bt[0])} по {stamp(bt[-1])}, в остальное время — относительная высота '
            f'контроллера. При исходной нулевой высоте использованы пиксельные шаги повтора ПК '
            f'(их суммарная длина {sum(abs(motion[proxy])):.2f} м).')
    write_report(out/'index.html', flight.name+' · орто-ФК 64×36 · барометр', note, data)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('flight','replay','out'):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    main(args.flight, args.replay, args.out)
