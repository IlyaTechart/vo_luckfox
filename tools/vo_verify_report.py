#!/usr/bin/env python3
"""@file vo_verify_report.py
@brief Независимая проверка прогона VO против GPS: карта двух треков с общим ползунком, метрики FULL и S1..S6,
модель реального времени по замерам платы.

Правило совмещения то же, что в vo_benchmark.py: общий старт и начальный курс на каждом участке, масштаб 1.
Папка полёта только читается.

Запуск из корня проекта:
  tools/webui/.venv/bin/python tools/vo_verify_report.py ИМЯ_ПРОГОНА [--out файл.html]
где ИМЯ_ПРОГОНА — папка в desktop/logs/goal_3pct/runs/ (нужен metric.csv).
"""
import argparse
import csv
import html
import json
from pathlib import Path

import numpy as np

from vo_benchmark import DEFAULT_FLIGHT, SEGMENTS, WORK_ROOT, evaluate_segment

ROOT = Path(__file__).resolve().parents[1]  ##< Корень проекта.
STEP_S = 0.1  ##< Шаг точек на карте и графиках, с.


def load_run(run_dir, info):
    """@brief Прочитать metric.csv прогона.
    @param run_dir Папка прогона. @param info Шкала времени из кэша полёта.
    @return Словарь массивов: время от начала записи, координаты в осях отчёта, путь, режим, мс, высота, источник.
    """
    with (run_dir / 'metric.csv').open(encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    rot = complex(info['rot_real'], info['rot_imag'])
    xy = np.array([complex(float(r['x']), float(r['y'])) for r in rows])
    return {
        't': np.array([float(r['t']) - info['origin_t'] for r in rows]),
        'xy': (xy - xy[0]) * rot,
        'dist': np.array([float(r['dist']) for r in rows]),
        'mode': np.array([int(r['mode']) for r in rows]),
        'ms': np.array([float(r['ms']) for r in rows]),
        'h': np.array([float(r['h']) for r in rows]),
        'src': [r.get('src', '') for r in rows],
        'abs_t': np.array([float(r['t']) for r in rows]),
    }


def realtime_model(abs_t, ms, capacity=6, period_hint=0.04):
    """@brief Модель одного ядра: кадр приходит в момент экспозиции, обрабатывается столько, сколько мерила плата.
    Очередь ожидания ограничена; при переполнении кадр теряется. Передача по USB в модель не входит.
    @param abs_t Время экспозиций, с. @param ms Замер обработки кадра на плате, мс.
    @param capacity Ёмкость очереди ожидающих кадров. @param period_hint Номинальный период камеры, с.
    @return Словарь: число потерь, задержка средняя / p95 / максимум, мс, загрузка ядра.
    """
    busy_until = -1e9
    waiting = []  # моменты окончания обработки кадров, стоящих в очереди или в работе
    dropped = 0
    lat = []
    for t, d in zip(abs_t, ms / 1000.0):
        waiting = [x for x in waiting if x > t]
        if len(waiting) > capacity:
            dropped += 1
            continue
        start = max(t, busy_until)
        busy_until = start + d
        waiting.append(busy_until)
        lat.append((busy_until - t) * 1000)
    lat = np.array(lat)
    span = abs_t[-1] - abs_t[0]
    return {
        'frames': int(len(abs_t)), 'dropped': int(dropped),
        'lat_mean': float(lat.mean()), 'lat_p95': float(np.percentile(lat, 95)), 'lat_max': float(lat.max()),
        'load_pct': float(100 * ms.sum() / 1000 / span) if span > 0 else 0.0,
        'over40': int(np.sum(ms > 40)), 'ms_mean': float(ms.mean()), 'ms_p95': float(np.percentile(ms, 95)),
        'ms_max': float(ms.max()), 'period_ms': float(np.median(np.diff(abs_t)) * 1000),
    }


def view_series(board, run, a, b, metrics):
    """@brief Ряды для одной вкладки отчёта на равномерной сетке времени видео.
    @param board Данные исходного отчёта GPS. @param run Прогон. @param a,b Границы участка по видео, с.
    @param metrics Результат evaluate_segment (угол совмещения).
    @return Словарь рядов для JSON.
    """
    bc, bv = np.asarray(board['t']), np.asarray(board['video'])
    gps_v = np.interp(board['gt'], bc, bv)
    gps_full = np.asarray(board['gx']) + 1j * np.asarray(board['gy'])
    grid = np.arange(a, b + 1e-9, STEP_S)
    clock = np.interp(grid, bv, bc)
    gps = np.interp(grid, gps_v, gps_full)
    gps -= gps[0]
    vo = np.interp(clock, run['t'], run['xy'])
    vo = (vo - vo[0]) * np.exp(1j * np.radians(metrics['align_deg']))
    # Путь GPS — по ломаной исходных точек GPS, как в судье.
    keep = (gps_v > a) & (gps_v < b)
    gt = np.r_[a, gps_v[keep], b]
    gz = np.interp(gt, gps_v, gps_full)
    gdist = np.interp(grid, gt, np.r_[0, np.cumsum(np.abs(np.diff(gz)))])
    vd = np.interp(clock, run['t'], run['dist'])
    idx = np.clip(np.searchsorted(run['t'], clock, side='right') - 1, 0, len(run['t']) - 1)
    h = run['h'][idx]

    def r(x, n=2):
        """@brief Округление для компактного JSON."""
        return np.round(np.asarray(x, dtype=float), n).tolist()

    return {
        'v': r(grid, 1), 'gx': r(gps.real), 'gy': r(gps.imag), 'vx': r(vo.real), 'vy': r(vo.imag),
        'err': r(np.abs(vo - gps)), 'gd': r(gdist, 1), 'vd': r(vd - vd[0], 1),
        'h': [None if not np.isfinite(x) else round(float(x), 2) for x in h],
        'lost': [int(run['mode'][i] == 2) for i in idx],
    }


def main():
    """@brief Построить автономный HTML-отчёт по готовому прогону."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run')
    ap.add_argument('--out', type=Path)
    ap.add_argument('--title', default='')
    args = ap.parse_args()
    flight = DEFAULT_FLIGHT
    run_dir = WORK_ROOT / 'runs' / args.run
    info = json.loads((WORK_ROOT / '_cache' / flight.name / 'timeline.json').read_text(encoding='utf-8'))
    board = json.JSONDecoder().raw_decode(
        (flight / 'track_compare.html').read_text(encoding='utf-8').split('const D = ', 1)[1])[0]
    run = load_run(run_dir, info)
    summary = json.loads((run_dir / 'summary.json').read_text(encoding='utf-8')) \
        if (run_dir / 'summary.json').exists() else {}

    views = {}
    table = []
    spans = [('FULL', SEGMENTS['S1'][0], SEGMENTS['S6'][1], 'Весь активный полёт, одно совмещение на взлёте')]
    spans += [(k, a, b, d) for k, (a, b, d) in SEGMENTS.items()]
    for key, a, b, desc in spans:
        m = evaluate_segment(board, run['t'], run['xy'], run['dist'], run['mode'], run['ms'], a, b)
        m['key'], m['description'] = key, desc
        table.append(m)
        views[key] = view_series(board, run, a, b, m)

    # Модель реального времени только по активной части (там, где есть движение и все поправки).
    t0 = float(np.interp(SEGMENTS['S1'][0], board['video'], board['t']))
    t1 = float(np.interp(SEGMENTS['S6'][1], board['video'], board['t']))
    act = (run['t'] >= t0) & (run['t'] <= t1)
    rt = realtime_model(run['abs_t'][act], run['ms'][act]) if run['ms'][act].max() > 3 else None

    data = {'views': views, 'table': table, 'rt': rt, 'where': summary.get('where', '?'),
            'run': args.run, 'flight': flight.name}
    template = (Path(__file__).parent / 'vo_verify_report.html').read_text(encoding='utf-8')
    plotly = (Path(__file__).parent / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8')
    title = args.title or f'{flight.name} · {args.run}'
    out = args.out or (run_dir / 'verify.html')
    page = (template.replace('__TITLE__', html.escape(title))
            .replace('__PLOTLY__', plotly)
            .replace('__DATA__', json.dumps(data, ensure_ascii=False, allow_nan=False).replace('<', r'\u003c')))
    Path(out).write_text(page, encoding='utf-8')
    for m in table:
        print(f"{m['key']:4s} {m['span_label']:15s} GPS {m['gps_m']:7.1f} VO {m['vo_m']:7.1f} "
              f"RMSE {m['rmse_m']:5.1f} м ({m['rmse_pct']:.2f}%) конец {m['end_err_m']:5.1f} м "
              f"({m['end_err_pct']:.2f}%) {'PASS' if m['pass_3pct'] else 'FAIL'}")
    if rt:
        print('realtime:', json.dumps({k: round(v, 2) if isinstance(v, float) else v for k, v in rt.items()},
                                      ensure_ascii=False))
    print('report:', out)


if __name__ == '__main__':
    main()
