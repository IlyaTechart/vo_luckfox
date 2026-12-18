"""@file vo_hybrid_report.py
@brief Сравнение GPS с готовым прогоном орто-ФК или экспериментом H1 + H3.
Для бортовых координат передайте --run ИМЯ после полного vo_benchmark.py.
Запись за 4 или 10 декабря выбирается из summary.json. Ключ --web открывает
доступ к одному готовому отчёту на локальном сервере через /static/vo-replays/.
Запуск из корня проекта после прогона и выгрузки IMU0 из 00000056.BIN
командой tools/webui/.venv/bin/python tools/vo_hybrid_report.py.
Два аппаратных повтора с RMSE по пути — --distance-runs zero_final_1215_a zero_final_1215_b --web.
"""
import argparse
import json
import os
import re
from pathlib import Path

import numpy as np

from vo_benchmark import (CAPTURE_CLOCK_FLIGHTS, DECEMBER4_FLIGHT, DECEMBER16_FLIGHT, DEFAULT_FLIGHT, SEGMENTS, WORK_ROOT,
                          december4_reference, december4_schedule, december16_schedule, evaluate_segment)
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


def make_view(board, track, start, end, distance=False):
    """@brief Построить линии на узлах интегрирования ошибки эталонного судьи.
    @param board Исходный отчёт с GPS и соответствием двух шкал времени.
    @param track Аргументы VO для evaluate_segment.
    @param start Начало участка видео, с.
    @param end Конец участка видео, с.
    @param distance Добавить путь GPS и накопленную RMSE с начала интервала.
    @return Метрики и массивы времени, координат GPS и VO для браузера.
    """
    stats = evaluate_segment(board, *track, start, end)
    video = np.asarray(board['video'])
    clock = board['t']
    frames = np.r_[start, video[(video > start) & (video < end)], end]
    gps_time = np.interp(board['gt'], clock, video)
    # За границей видео несколько GPS-фиксаций могут получить время последнего кадра.
    # Как у судьи, сначала ограничиваем ломаную GPS, затем добавляем узлы кадров.
    gps_grid = np.r_[start, gps_time[(gps_time > start) & (gps_time < end)], end]
    gps_xy = np.asarray(board['gx']) + 1j * np.asarray(board['gy'])
    nodes = np.interp(gps_grid, gps_time, gps_xy)
    times = np.union1d(frames, gps_grid)
    gps = np.interp(times, gps_grid, nodes - nodes[0])
    vo = np.interp(np.interp(frames, video, clock), track[0], track[1])
    vo -= vo[0]
    # В отчёте судьи угол округлён. Используем те же исходные точки для точного поворота.
    ref = np.interp(frames, gps_time, gps_xy) - nodes[0]
    i = np.flatnonzero((frames >= start + 1) & (abs(ref) >= 5) & (abs(vo) >= 5))[0]
    vo = np.interp(times, frames, vo * np.exp(1j * np.angle(ref[i] / vo[i])))
    err = abs(vo - gps)
    if round(float(err[-1]), 2) != stats['end_err_m'] or round(float(err.max()), 2) != stats['max_err_m']:
        raise ValueError('Расхождение на графике не совпадает с оценкой судьи')
    view = dict(stats=stats, t=times.round(7).tolist(), **{
        key: values.round(4).tolist() for key, values in
        [('gx', gps.real), ('gy', gps.imag), ('vx', vo.real), ('vy', vo.imag)]
    })
    if distance:
        # Время остаётся весом, как у судьи. Путь задаёт только ось графика.
        delta = vo - gps
        product = (delta[:-1].conj() * delta[1:]).real
        area = np.diff(times) * (err[:-1]**2 + product + err[1:]**2) / 3.0
        rmse = np.r_[0., np.sqrt(np.cumsum(area) / (times[1:] - times[0]))]
        path = np.r_[0., np.cumsum(np.abs(np.diff(gps)))]
        if (round(float(rmse[-1]), 2) != stats['rmse_m'] or
                round(float(path[-1]), 2) != stats['gps_m']):
            raise ValueError('Конец кривой RMSE расходится с метриками участка')
        view['distance'] = path.round(6).tolist()
        view['rmse'] = rmse.round(6).tolist()
        # Для выбора по худшему участку нужны доли процента до округления таблицы.
        view['rmse_pct_exact'] = float(100 * rmse[-1] / path[-1])
        view['end_pct_exact'] = float(100 * err[-1] / path[-1])
    return view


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


def load_views(tag, distance=False):
    """@brief Загрузить и проверить полный прогон и отдельные участки.
    @param tag Имя прогона в runs/ или None для старого эксперимента.
    @param distance Добавить кривые накопленной RMSE.
    @return Имя полёта, место расчёта, описание и данные для графиков.
    """
    if tag is not None and not re.fullmatch(r'[a-zA-Z0-9_-]+', tag):
        raise ValueError('Укажите имя прогона без пути')
    run = WORK_ROOT / 'runs' / (tag or 'h4_pc_all')
    flight = DEFAULT_FLIGHT
    if tag:
        summary = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
        options = {f.name: f for f in (*CAPTURE_CLOCK_FLIGHTS, DECEMBER16_FLIGHT, DEFAULT_FLIGHT)}
        flight = options[summary['flight']]
    cache = WORK_ROOT / '_cache' / flight.name
    info = json.loads((cache / 'timeline.json').read_text(encoding='utf-8'))
    segments = SEGMENTS
    if flight == DECEMBER16_FLIGHT:
        segments = december16_schedule()
    overrides = []
    if flight in CAPTURE_CLOCK_FLIGHTS:
        info, segments = december4_schedule(flight, info)
        overrides = ['-phase-ortho', '1', '-phase-undistort', '1']
    metric = np.genfromtxt(run / 'metric.csv', delimiter=',', names=True, dtype=None, encoding='utf-8')
    if tag:
        if summary.get('mode') == 'phase' and summary.get('usb128'):
            for width in ('64', '128'):
                if summary['overrides'] == overrides + ['-phase-width', width]:
                    overrides += ['-phase-width', width]
                    break
        if (summary['flight'] != flight.name or summary['overrides'] != overrides or
                summary['processed_frames'] != len(metric) or len(metric) != len(info['capture_video_s']) or
                'FULL' not in summary['segments'] or 'rotation_rad' not in metric.dtype.names or
                not (run / 'gyro.txt').is_file()):
            raise ValueError('Нужен полный прогон с гироскопом и штатными настройками')
        check_exposures(flight, metric)
        # Все поправки уже применены до записи metric.csv на устройстве.
        xy = metric['x'] + 1j * metric['y']
        xy -= xy[0]
        dist = metric['dist']
        host = 'RV1106 · повтор по USB' if summary['where'].startswith('board') else 'ПК · повтор'
        gyro = 'SCALED_IMU' if flight == DECEMBER16_FLIGHT else 'IMU0'
        preparation = ('ПК заранее подготовил пакеты яркости 128×72 и границы пятна. '
                       if summary.get('usb128') else
                       'Время от начала расчёта поправки до результата ФК включает уменьшение кадра. ')
        note = ('Координаты взяты из metric.csv без повторной коррекции. '
                f'При расчёте использованы отсчёты {gyro} до текущей экспозиции включительно. '
                f'{preparation}'
                'Передача, расчёт метров и запись в замер не входят. '
                'На активном участке среднее время %.2f мс, p95 %.2f мс.' %
                (summary['segments']['FULL']['ms_mean'], summary['segments']['FULL']['ms_p95']))
        if 'pace' in summary:
            pace = summary['pace']
            host += ' · 25 кадров/с'
            note += (f" Измеренная частота подачи {pace['fps']:.3f} кадра/с."
                     f" В 95% случаев опоздание старта не превышало {pace['late_p95_ms']:.3f} мс."
                     f" За пределы окна 40 мс вышло кадров за всю запись — {pace['missed_deadlines']}."
                     " В расчёте VO сохранены исходные метки экспозиций и разрывы между ними.")
    else:
        imu = np.loadtxt(DEFAULT_FLIGHT / 'flight_controller/imu.csv', delimiter=',', skiprows=1)
        xy, dist = corrected_track(metric, np.loadtxt(cache / 'meta.txt'), info['capture_video_s'], imu)
        host = 'ПК · эксперимент'
        note = ('Офлайн-пересчёт сохранённых шагов ФК на ПК. '
                'Интерполяция использует отсчёты до и после экспозиции.')
    xy *= complex(info['rot_real'], info['rot_imag'])
    track = metric['t'] - info['origin_t'], xy, dist, metric['mode'], metric['ms']

    # GPS нужен лишь для оценки уже готового маршрута.
    if flight in CAPTURE_CLOCK_FLIGHTS:
        board = december4_reference(flight, info)
    else:
        html = (flight / 'track_compare.html').read_text(encoding='utf-8')
        board = json.JSONDecoder().raw_decode(html.split('const D = ', 1)[1])[0]
    views = {'FULL': make_view(board, track, segments['S1'][0], segments['S6'][1], distance)}
    if tag:
        start, end = np.interp(views['FULL']['stats']['span_video_s'], board['video'], board['t'])
        times = metric['ms'][(track[0] >= start) & (track[0] <= end)]
        note += f' Дольше 40 мс обрабатывались {int((times > 40).sum())} из {len(times)} кадров.'
    for key, (start, end, _) in segments.items():
        views[key] = make_view(board, track, start, end, distance)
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
        views['ALL'] = make_view(board, track, *bounds, distance=distance)
    result = dict(flight=flight.name, host=host, note=note, views=views)
    if tag:
        result['platform'] = 'RV1106 · USB' if summary['where'].startswith('board') else 'ПК'
        result['grid'] = '128×72' if overrides[-2:] == ['-phase-width', '128'] else '64×36'
        if 'phase_timing' in summary:
            lines = (run / 'replay.err').read_text().splitlines()
            if 'PHASE input=128x72 grid=' + result['grid'].replace('×', 'x') not in lines:
                raise ValueError('Сетка ФК в журнале не совпала с параметрами повтора')
            result.update(phase=summary['phase_timing'], step=summary['step_timing'],
                          frames=len(metric), pace=summary['pace'],
                          phase_over=sum(float(line.split()[2]) > 40 for line in lines
                                         if line.startswith('PHASE_MS ')))
    if tag and summary.get('phase_study') == 'both':
        if 'mean_age_s' not in metric.dtype.names:
            raise ValueError('Нет покадровой диагностики сглаживания X,Y')
        result['method'] = 'Поправка направления по гироскопу и ATTITUDE · Адаптивное сглаживание X,Y'
        result['note'] += ' Окно сглаживания до 480 мс. Координаты показаны на момент выдачи.'
    return result


def main():
    """@brief Собрать автономную страницу для одного или нескольких прогонов. @return Ничего."""
    parser = argparse.ArgumentParser(description='Сравнение GPS и орто-ФК')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--run', help='Имя полного прогона с гироскопом в runs/')
    group.add_argument('--distance-runs', nargs='+', help='Повторы RV1106 или ПК с графиками RMSE по пути GPS')
    parser.add_argument('--web', action='store_true', help='Сделать HTML доступным в локальном веб-интерфейсе')
    args = parser.parse_args()
    if args.web and not (args.run or args.distance_runs):
        parser.error('Для --web укажите --run или --distance-runs')
    try:
        if args.distance_runs:
            data = [load_views(name, distance=True) for name in args.distance_runs]
            tag = '_'.join(args.distance_runs) + '_rmse'
            template = Path(__file__).with_name('vo_distance_report.html').read_text(encoding='utf-8')
        else:
            tag = args.run
            result = load_views(tag)
            data = result['views']
            template = Path(__file__).with_suffix('.html').read_text(encoding='utf-8')
            template = template.replace('__HOST__', result['host']).replace('__METHOD__', result['note'])
            template = template.replace('__FLIGHT__', result['flight'])
            template = template.replace('орто-ФК 64×36', 'орто-ФК ' + result['grid'])
    except ValueError as exc:
        parser.error(str(exc))
    output = WORK_ROOT / ('reports/' + tag if tag else 'hybrid_6of6')
    output.mkdir(parents=True, exist_ok=True)
    plotly = (Path(__file__).parent / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8')
    page = template.replace('__VIEWS__', json.dumps(
        data, allow_nan=False, separators=(',', ':'))).replace('__PLOTLY__', plotly)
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
