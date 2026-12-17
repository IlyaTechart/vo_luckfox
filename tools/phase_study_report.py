"""@file phase_study_report.py
@brief Сравнение четырёх непрерывных ПК-прогонов орто-ФК на пяти записях.
Запуск после vo_benchmark.py с тегами p17_{base,heading,position,both}_{022,023,04,10,16}
командой tools/webui/.venv/bin/python tools/phase_study_report.py.
"""
import contextlib
import csv
import io
import json
from pathlib import Path

import numpy as np

from vo_hybrid_report import WORK_ROOT, load_views

DAYS = ('022', '023', '04', '10', '16')  # Идентификаторы записей в тегах стенда.
MODES = ('base', 'heading', 'position', 'both')  # Полный факторный эксперимент.
OUTPUT = WORK_ROOT / 'phase17' / 'public'


def diagnostics(view):
    """@brief Разложить ошибку финиша вдоль и влево от последней хорды GPS.
    @param view Синхронные траектории судьи с начальной привязкой.
    @return Метрики и время наибольшего отклонения. При остановке проекции пусты.
    """
    gps = np.array(view['gx']) + 1j*np.array(view['gy'])
    diff = np.array(view['vx']) + 1j*np.array(view['vy']) - gps
    t = view['t']
    # Если аппарат уже стоит, направление в конце плохо определено.
    chord = gps[-1] - np.interp(max(t[0], t[-1]-5.), t, gps)
    proj = diff[-1] * chord.conjugate()/abs(chord) if abs(chord) >= 1 else None
    return dict(view['stats'], peak_s=t[int(np.argmax(abs(diff)))],
                along=None if proj is None else round(proj.real, 3),
                cross=None if proj is None else round(proj.imag, 3))


def collect(day, rows):
    """@brief Сверить необработанный сдвиг ФК, экспозиции и выходы независимых прогонов.
    @param day Обозначение полёта.
    @param rows Общий список строк сводной таблицы.
    @return Совмещённые точки графиков, статистика и имя записи.
    """
    data, tracks = {}, {}
    for mode in MODES:
        tag = f'p17_{mode}_{day}'
        folder = WORK_ROOT / 'runs' / tag
        summary = json.loads((folder / 'summary.json').read_text())
        if (summary['where'] != 'pc' or summary['mode'] != 'phase' or
                (summary['phase_study'] or 'base') != mode):
            raise ValueError(tag)
        with contextlib.redirect_stdout(io.StringIO()):
            report = load_views(tag, distance=True)
        tracks[mode] = np.genfromtxt(folder / 'metric.csv', names=True, delimiter=',')
        if mode == 'base':
            flight = report['flight']
        if flight != report['flight']:
            raise ValueError(f'Разные исходные записи для {tag}')
        for field in ('frame', 't', 'px_x', 'px_y', 'psi', 'resp', 'mode', 'h'):
            np.testing.assert_array_equal(tracks[mode][field], tracks['base'][field])
        # После поворота вектора его норма может отличаться на последний знак CSV.
        np.testing.assert_allclose(tracks[mode]['dist'], tracks['base']['dist'], rtol=0, atol=1.01e-8)
        for key, view in report['views'].items():
            stats = diagnostics(view)
            rows.append(dict(flight=flight, mode=mode, segment=key, **stats))
            if mode == 'base':
                data[key] = {k: view[k] for k in ('t', 'gx', 'gy', 'distance')}
            if view['t'] != data[key]['t']:
                raise ValueError(f'Разные шкалы времени для {tag}')
            data[key][mode] = dict(x=view['vx'], y=view['vy'], r=view['rmse'], stats=stats)
    for smooth, current in [('both', 'heading'), ('position', 'base')]:
        for field in ('x', 'y'):
            np.testing.assert_array_equal(tracks[smooth]['current_'+field], tracks[current][field])
        np.testing.assert_array_equal(tracks[smooth]['rotation_rad'], tracks[current]['rotation_rad'])
    print(day, flight, len(tracks['base']), 'кадров')
    return dict(flight=flight, views=data)


def main():
    """@brief Сформировать автономный HTML и полный CSV. @return Ничего."""
    OUTPUT.mkdir(exist_ok=True, parents=True)
    rows = []
    data = {day: collect(day, rows) for day in DAYS}
    with (OUTPUT / 'metrics.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], delimiter=';')
        writer.writeheader()
        writer.writerows(rows)
    root = Path(__file__).parent
    template = (root / 'phase_study.html').read_text(encoding='utf-8')
    plotly = (root / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8')
    payload = json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(',', ':'))
    page = template.replace('__DATA__', payload).replace('__PLOTLY__', plotly)
    (OUTPUT / 'index.html').write_text(page, encoding='utf-8')


if __name__ == '__main__':
    main()
