#!/usr/bin/env python3
"""@file board_replay_report.py
@brief Карта аппаратного прогона орто-ФК с общей шкалой времени GPS и VO.
Запуск: board_replay_report.py КАТАЛОГ_ПРОГОНА КАТАЛОГ_ПОЛЁТА
Входы: tracks.csv, metric.csv, meta.txt, height/heights.csv и исходный отчёт GPS.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from track_compare import write_report


def render(replay, flight):
    """@brief Переносит измеренные ряды аппаратного прогона в штатный интерактивный отчёт.
    @param replay Каталог эксперимента. @param flight Каталог исходной записи с GPS.
    """
    tracks = np.genfromtxt(replay / 'tracks.csv', names=True, delimiter=',')
    metric = np.genfromtxt(replay / 'metric.csv', names=True, delimiter=',', dtype=None, encoding='utf-8')
    height = np.genfromtxt(replay / 'height/heights.csv', names=True, delimiter=',', dtype=None, encoding='utf-8')
    with (replay / 'meta.txt').open() as meta:
        start = float(next(meta).split()[1])
    html = (flight / 'track_compare.html').read_text(encoding='utf-8')
    gps, _ = json.JSONDecoder().raw_decode(html.split('const D = ', 1)[1])
    t = tracks['video_s']
    frame_times = metric['t'] - start
    if (not np.array_equal(height['id'], metric['id']) or not np.array_equal(t, gps['video'])
            or not np.all(np.diff(t) > 0) or not np.all(np.diff(frame_times) > 0)
            or t[0] < frame_times[0] or t[-1] > frame_times[-1]):
        raise ValueError('Не совпали кадры или шкала времени аппаратного прогона и GPS')

    # В точках между экспозициями показываем состояние последнего обработанного кадра.
    frames = np.searchsorted(frame_times, t + 1e-9, side='right') - 1
    dist = np.interp(t, frame_times, metric['dist'])
    dist -= dist[0]
    xy = np.column_stack((tracks['vo_e'], tracks['vo_n']))
    pos = np.column_stack((tracks['gps_e'], tracks['gps_n']))
    if not np.array_equal(pos, np.column_stack((gps['px'], gps['py']))):
        raise ValueError('Координаты GPS принадлежат другому отчёту')
    # Дополнительная серая линия сохраняет абсолютный курс и общий старт.
    steps = xy - xy[0]
    energy = np.trapezoid(np.sum(steps**2, axis=1), t)
    scale = np.trapezoid(np.sum(steps * (pos-pos[0]), axis=1), t) / energy if energy > 0 else 1
    scaled = xy[0] + steps * scale
    error = tracks['error_m']
    data = {k: gps[k] for k in ('t', 'video', 'gt', 'gx', 'gy', 'gps_info', 'px', 'py', 'gdist')}
    data.update(rx=xy[:, 0].tolist(), ry=xy[:, 1].tolist(), sx=scaled[:, 0].tolist(), sy=scaled[:, 1].tolist(),
                vdist=dist.tolist(), diff=(dist - gps['gdist']).tolist(), err1=error.tolist(),
                err2=np.linalg.norm(scaled-pos, axis=1).tolist(),
                rmse=float(np.sqrt(np.trapezoid(error**2, t) / (t[-1]-t[0]))),
                h=[float(v) if np.isfinite(v) else None for v in height['used'][frames]],
                mode=[('OK', 'PRED', 'LOST')[v] for v in metric['mode'][frames]], focusWindow=25)
    write_report(replay / 'index.html', flight.name + ' · Бортовая орто-ФК 64×36',
                 'Аппаратный прогон RV1106. Общий старт и абсолютный курс контроллера. '
                 'Для пунктирной линии сохранён штатный масштаб VO.',
                 data, '<p><a href="#video=97.5&amp;window=25">Участок 1:25–1:50</a> · '
                       '<a href="tracks.csv">Покадровая таблица</a></p>')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replay', type=Path)
    parser.add_argument('flight', type=Path)
    args = parser.parse_args()
    render(args.replay, args.flight)
