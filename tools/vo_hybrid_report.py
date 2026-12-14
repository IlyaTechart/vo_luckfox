"""@file vo_hybrid_report.py
@brief Сравнение GPS с готовым прогоном орто-ФК или экспериментом H1 + H3.
Для бортовых координат передайте --run ИМЯ после полного vo_benchmark.py.
Запись за 4 или 10 декабря выбирается из summary.json. Ключ --web открывает
доступ к одному готовому отчёту на локальном сервере через /static/vo-replays/.
Запуск из корня проекта после прогона и выгрузки IMU0 из 00000056.BIN
командой tools/webui/.venv/bin/python tools/vo_hybrid_report.py.
"""
import argparse
import json
import os
import re
from pathlib import Path

import numpy as np

from vo_benchmark import (DECEMBER4_FLIGHT, DEFAULT_FLIGHT, SEGMENTS, WORK_ROOT,
                          december4_reference, december4_schedule, evaluate_segment)
from webui.flight_timing import log_rows


def corrected_track(metric, meta, video, imu):
    """@brief Повторить офлайн-поправки курса и высоты из раздела 6 goal_3pct.md.
    @param metric Карта шагов орто-ФК из metric.csv.
    @param meta Углы и высота контроллера в порядке экспозиций.
    @param video Время экспозиций на шкале видео, с.
    @param imu Гироскоп IMU0 с временной привязкой к видео.
    @return Комплексная траектория в осях VO и длина пути, м.
    """
    if not np.array_equal(metric['frame'], meta[:, 1]) or len(video) != len(metric):
        raise ValueError('Порядок кадров прогона и кэша различается')
    t = imu[:, 1]
    if np.any(imu[:, 2] != 0) or np.any(np.diff(t) <= 0):
        raise ValueError('Нужна упорядоченная серия IMU0')
    # Сравниваем изменение курса ATT с интегралом гироскопа в горизонтальной системе.
    roll, pitch = np.radians([np.interp(t, video, meta[:, k]) for k in (4, 5)])
    omega = (imu[:, 4] * np.sin(roll) + imu[:, 5] * np.cos(roll)) / np.cos(pitch)
    gyro = np.r_[0, np.cumsum(0.5 * (omega[1:] + omega[:-1]) * np.diff(t))]
    att = np.unwrap(np.radians(np.nan_to_num(meta[:, 6])))
    delta = att - np.interp(video, t, gyro)
    # Шаг выражен в осях предыдущей экспозиции. Постоянный угол уйдёт при совмещении.
    rotation = np.exp(0.8j * np.r_[delta[0], delta[:-1]])

    # При отказе лазера сохраняем последнюю подтверждённую разность высот.
    h = metric['h']
    fc = np.r_[np.nan, 0.5 * (meta[:-1, 7] + meta[1:, 7])]
    valid = (metric['mode'] == 0) & np.isfinite(h + fc)
    confirmed = valid & (metric['reason'] == 'laser_confirmed')
    prev = np.maximum.accumulate(np.where(confirmed, np.arange(len(video)), 0))
    use = valid & (metric['reason'] == 'laser_rejected') & (h > 0.1) & confirmed[prev]
    gain = np.ones(len(video))
    gain[use] = np.maximum(0.1, fc[use] + (h - fc)[prev[use]]) / h[use]

    xy = metric['x'] + 1j * metric['y']
    steps = np.diff(xy, prepend=xy[0])
    # Сохраняем учёт прогнозов в скалярной длине пути, как в MetricTrack.
    lengths = np.diff(metric['dist'], prepend=metric['dist'][0])
    return np.cumsum(steps * gain * rotation), np.cumsum(lengths * gain)


def make_view(board, track, start, end):
    """@brief Построить линии на узлах интегрирования ошибки эталонного судьи.
    @param board Исходный отчёт с GPS и соответствием двух шкал времени.
    @param track Аргументы VO для evaluate_segment.
    @param start Начало участка видео, с.
    @param end Конец участка видео, с.
    @return Метрики и массивы времени, координат GPS и VO для браузера.
    """
    stats = evaluate_segment(board, *track, start, end)
    video = np.asarray(board['video'])
    clock = board['t']
    frames = np.r_[start, video[(video > start) & (video < end)], end]
    gps_time = np.interp(board['gt'], clock, video)
    times = np.union1d(frames, gps_time[(gps_time > start) & (gps_time < end)])
    gps = np.interp(times, gps_time, np.asarray(board['gx']) + 1j * np.asarray(board['gy']))
    gps -= gps[0]
    vo = np.interp(np.interp(frames, video, clock), track[0], track[1])
    vo -= vo[0]
    # В отчёте судьи угол округлён. Используем те же исходные точки для точного поворота.
    ref = gps[np.searchsorted(times, frames)]
    i = np.flatnonzero((frames >= start + 1) & (abs(ref) >= 5) & (abs(vo) >= 5))[0]
    vo = np.interp(times, frames, vo * np.exp(1j * np.angle(ref[i] / vo[i])))
    err = abs(vo - gps)
    if round(float(err[-1]), 2) != stats['end_err_m'] or round(float(err.max()), 2) != stats['max_err_m']:
        raise ValueError('Расхождение на графике не совпадает с оценкой судьи')
    return dict(stats=stats, t=times.round(7).tolist(), **{
        key: values.round(4).tolist() for key, values in
        [('gx', gps.real), ('gy', gps.imag), ('vx', vo.real), ('vy', vo.imag)]
    })


def check_exposures(flight, metric):
    """@brief Сверить идентификаторы и метки экспозиций с индексом исходного видео.
    @param flight Папка исходной записи.
    @param metric Результат полного повтора в исходном порядке.
    @return Ничего. При пропуске или перестановке кадров выдаёт ошибку.
    """
    index = list(log_rows(flight / 'video_index.csv'))
    if (not np.array_equal(metric['frame'], [int(r['frame']) for r in index]) or
            not np.array_equal(np.rint(metric['t'] * 1e9).astype(np.int64),
                               [int(r['capture_ns']) for r in index])):
        raise ValueError('Прогон не совпадает с video_index.csv по кадрам или времени')


def main():
    """@brief Собрать автономную страницу для полёта 003. @return Ничего."""
    parser = argparse.ArgumentParser(description='Сравнение GPS и орто-ФК полёта 003')
    parser.add_argument('--run', help='Имя полного прогона с гироскопом в runs/')
    parser.add_argument('--web', action='store_true', help='Сделать HTML доступным в локальном веб-интерфейсе')
    args = parser.parse_args()
    tag = args.run
    if args.web and not tag:
        parser.error('Для --web укажите --run')
    if tag is not None and not re.fullmatch(r'[a-zA-Z0-9_-]+', tag):
        parser.error('Укажите имя прогона без пути')
    run = WORK_ROOT / 'runs' / (tag or 'h4_pc_all')
    flight = DEFAULT_FLIGHT
    if tag:
        summary = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
        if summary['flight'] == DECEMBER4_FLIGHT.name:
            flight = DECEMBER4_FLIGHT
    cache = WORK_ROOT / '_cache' / flight.name
    info = json.loads((cache / 'timeline.json').read_text(encoding='utf-8'))
    segments = SEGMENTS
    overrides = []
    if flight == DECEMBER4_FLIGHT:
        info, segments = december4_schedule(flight, info)
        overrides = ['-phase-ortho', '1', '-phase-undistort', '1']
    metric = np.genfromtxt(run / 'metric.csv', delimiter=',', names=True, dtype=None, encoding='utf-8')
    if tag:
        if (summary['flight'] != flight.name or summary['overrides'] != overrides or
                summary['processed_frames'] != len(metric) or len(metric) != len(info['capture_video_s']) or
                'FULL' not in summary['segments'] or 'rotation_rad' not in metric.dtype.names or
                not (run / 'gyro.txt').is_file()):
            parser.error('Нужен полный прогон полёта 003 с гироскопом и штатными настройками')
        check_exposures(flight, metric)
        # Все поправки уже применены до записи metric.csv на устройстве.
        xy = metric['x'] + 1j * metric['y']
        xy -= xy[0]
        dist = metric['dist']
        host = 'RV1106 · повтор по USB' if summary['where'].startswith('board') else 'ПК · повтор'
        note = ('Координаты взяты из metric.csv без повторной коррекции. '
                'При расчёте использованы отсчёты IMU0 до текущей экспозиции включительно. '
                'Время от начала расчёта поправки до результата ФК включает уменьшение кадра. '
                'Передача, расчёт метров и запись в замер не входят. '
                'На активном участке среднее время %.2f мс, p95 %.2f мс.' %
                (summary['segments']['FULL']['ms_mean'], summary['segments']['FULL']['ms_p95']))
    else:
        imu = np.loadtxt(DEFAULT_FLIGHT / 'flight_controller/imu.csv', delimiter=',', skiprows=1)
        xy, dist = corrected_track(metric, np.loadtxt(cache / 'meta.txt'), info['capture_video_s'], imu)
        host = 'ПК · эксперимент'
        note = ('Офлайн-пересчёт сохранённых шагов ФК на ПК. '
                'Интерполяция использует отсчёты до и после экспозиции.')
    xy *= complex(info['rot_real'], info['rot_imag'])
    track = metric['t'] - info['origin_t'], xy, dist, metric['mode'], metric['ms']

    # GPS нужен лишь для оценки уже готового маршрута.
    if flight == DECEMBER4_FLIGHT:
        board = december4_reference(flight, info)
    else:
        html = (flight / 'track_compare.html').read_text(encoding='utf-8')
        board = json.JSONDecoder().raw_decode(html.split('const D = ', 1)[1])[0]
    views = {'FULL': make_view(board, track, segments['S1'][0], segments['S6'][1])}
    if tag:
        start, end = np.interp(views['FULL']['stats']['span_video_s'], board['video'], board['t'])
        times = metric['ms'][(track[0] >= start) & (track[0] <= end)]
        note += f' Дольше 40 мс обрабатывались {int((times > 40).sum())} из {len(times)} кадров.'
    for key, (start, end, _) in segments.items():
        views[key] = make_view(board, track, start, end)
    for key, view in views.items():
        if tag and any(view['stats'][k] != summary['segments'][key][k] for k in
                       ('gps_m', 'vo_m', 'rmse_m', 'end_err_m', 'max_err_m', 'pass_3pct')):
            raise ValueError(f'Метрики {key} расходятся с summary.json')
        print(key, view['stats'])
    # На всей записи, включая стоянки, начальное направление может отличаться.
    # Этот дополнительный вид не входит в шесть зачётных участков.
    if tag:
        bounds = np.interp([max(track[0][0], board['gt'][0]), min(track[0][-1], board['gt'][-1])],
                           board['t'], board['video'])
        views['ALL'] = make_view(board, track, *bounds)
    output = WORK_ROOT / ('reports/' + tag if tag else 'hybrid_6of6')
    output.mkdir(parents=True, exist_ok=True)
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf-8')
    plotly = (Path(__file__).parent / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8')
    template = template.replace('__HOST__', host).replace('__METHOD__', note)
    page = template.replace('__FLIGHT__', flight.name).replace('__VIEWS__', json.dumps(
        views, allow_nan=False, separators=(',', ':'))).replace('__PLOTLY__', plotly)
    report = output / 'index.html'
    report.write_text(page, encoding='utf-8')
    if args.web:
        # Публикуем только HTML, не открывая доступ к остальным журналам.
        link = Path(__file__).resolve().parent / 'webui/static/vo-replays' / (tag + '.html')
        link.parent.mkdir(exist_ok=True)
        if not link.is_symlink() or link.resolve() != report:
            link.symlink_to(os.path.relpath(report, link.parent))
        print('/static/vo-replays/' + link.name)


if __name__ == '__main__':
    main()
