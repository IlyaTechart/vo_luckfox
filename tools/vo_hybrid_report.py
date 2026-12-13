"""@file vo_hybrid_report.py
@brief Сравнение GPS с готовым прогоном орто-ФК или экспериментом H1 + H3.
Для бортовых координат передайте --run gyro_board_all после полного vo_benchmark.py.
Запуск из корня проекта после прогона и выгрузки IMU0 из 00000056.BIN
командой tools/webui/.venv/bin/python tools/vo_hybrid_report.py.
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np

from vo_benchmark import DEFAULT_FLIGHT, SEGMENTS, WORK_ROOT, evaluate_segment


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


def main():
    """@brief Собрать автономную страницу для полёта 003. @return Ничего."""
    cache = WORK_ROOT / '_cache' / DEFAULT_FLIGHT.name
    info = json.loads((cache / 'timeline.json').read_text(encoding='utf-8'))
    parser = argparse.ArgumentParser(description='Сравнение GPS и орто-ФК полёта 003')
    parser.add_argument('--run', help='Имя полного прогона с гироскопом в runs/')
    tag = parser.parse_args().run
    if tag is not None and not re.fullmatch(r'[a-zA-Z0-9_-]+', tag):
        parser.error('Укажите имя прогона без пути')
    run = WORK_ROOT / 'runs' / (tag or 'h4_pc_all')
    metric = np.genfromtxt(run / 'metric.csv', delimiter=',', names=True, dtype=None, encoding='utf-8')
    if tag:
        summary = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
        if (summary['flight'] != DEFAULT_FLIGHT.name or summary['overrides'] or
                summary['processed_frames'] != len(metric) or len(metric) != len(info['capture_video_s']) or
                'FULL' not in summary['segments'] or 'rotation_rad' not in metric.dtype.names or
                not (run / 'gyro.txt').is_file()):
            parser.error('Нужен полный прогон полёта 003 с гироскопом и штатными настройками')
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
    html = (DEFAULT_FLIGHT / 'track_compare.html').read_text(encoding='utf-8')
    board = json.JSONDecoder().raw_decode(html.split('const D = ', 1)[1])[0]
    views = {'FULL': make_view(board, track, SEGMENTS['S1'][0], SEGMENTS['S6'][1])}
    if tag:
        start, end = np.interp(views['FULL']['stats']['span_video_s'], board['video'], board['t'])
        times = metric['ms'][(track[0] >= start) & (track[0] <= end)]
        note += f' Дольше 40 мс обрабатывались {int((times > 40).sum())} из {len(times)} кадров.'
    for key, (start, end, _) in SEGMENTS.items():
        views[key] = make_view(board, track, start, end)
    for key, view in views.items():
        if tag and any(view['stats'][k] != summary['segments'][key][k] for k in
                       ('gps_m', 'vo_m', 'rmse_m', 'end_err_m', 'max_err_m', 'pass_3pct')):
            raise ValueError(f'Метрики {key} расходятся с summary.json')
        print(key, view['stats'])
    output = WORK_ROOT / ('reports/' + tag if tag else 'hybrid_6of6')
    output.mkdir(parents=True, exist_ok=True)
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf-8')
    plotly = (Path(__file__).parent / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8')
    template = template.replace('__HOST__', host).replace('__METHOD__', note)
    page = template.replace('__FLIGHT__', DEFAULT_FLIGHT.name).replace('__VIEWS__', json.dumps(
        views, allow_nan=False, separators=(',', ':'))).replace('__PLOTLY__', plotly)
    (output / 'index.html').write_text(page, encoding='utf-8')


if __name__ == '__main__':
    main()
