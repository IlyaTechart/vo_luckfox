"""@file phase_circle_report.py
@brief Измерить радиус и ошибку трасс desktop/phase_circle.py. Запуск тем же Python с папкой прогонов.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from phase_circle import CASES, FPS, H, R, ROOT, schedule

KEYS = ('plain_H', 'plain_L', 'ortho_H', 'ortho_L', 'ortho_J')  # ///< Режимы трекера и высоты.


def circle_radius(xy):
    """@brief Оценить радиус по расстояниям до центра без преобразования самой траектории.
    @param xy Координаты траектории. @return Радиус в метрах.
    """
    matrix = np.column_stack((2*xy, np.ones(len(xy))))
    cx, cy, _ = np.linalg.lstsq(matrix, np.sum(xy**2, axis=1), rcond=None)[0]
    return float(np.linalg.norm(xy-[cx, cy], axis=1).mean())


def measure(folder, seed, case):
    """@brief Сверить все повторы с эталонным движением.
    @param folder Каталог опыта. @param seed Номер текстуры. @param case Имя опыта.
    @return Массив строк сводки и данные для трекера.
    """
    poses = np.loadtxt(folder/'truth.csv', delimiter=',', skiprows=1)
    np.testing.assert_allclose(poses, schedule(case), atol=1e-8)
    stationary = case.endswith('_stop')
    truth, axis = poses[:, 4:6], poses[:, 6:8]
    axis_radius = None if stationary else circle_radius(axis)
    if not stationary:
        assert abs(circle_radius(truth)-R) < 1e-6
        # Независимая проверка радиуса точки на земле относительно заданного центра дуги.
        roll, pitch = np.radians(CASES[case])
        expected_radius = np.hypot(R+H*np.tan(roll)/np.cos(pitch), H*np.tan(pitch))
        np.testing.assert_allclose(np.linalg.norm(axis-[R, 0], axis=1), expected_radius, atol=1e-7)
    else:
        np.testing.assert_allclose(truth, 0., atol=1e-9)
        assert abs(np.linalg.norm(axis, axis=1).max()-H*np.tan(np.radians(20))) < 1e-7
    rows = []
    traces = {'truth': truth, 'axis': axis}
    for key in KEYS:
        with (folder/(key+'.csv')).open() as f:
            samples = list(csv.DictReader(f))
        assert len(samples) == len(poses)
        for i, sample in enumerate(samples):
            assert int(sample['frame']) == i and abs(float(sample['t'])-10-i/FPS) < 1e-7
        xy = np.array([[float(sample[k]) for k in ('x', 'y')] for sample in samples])
        assert np.isfinite(xy).all()
        height = np.array([float(sample['h']) for sample in samples])
        assert np.max(np.abs([float(sample['rotation_rad']) for sample in samples])) < 1e-6
        if key.endswith('J'):
            assert all(s['src'] == 'jc02' for s in samples[2*FPS+1:])
            assert max(abs(height-H)) < .002
        elif key.endswith('H'):
            np.testing.assert_allclose(height, H, atol=1e-5)
        else:
            expected = poses[:, 8].copy()
            expected[1:] = (expected[1:]+expected[:-1])*.5
            np.testing.assert_allclose(height, expected, atol=1e-5)
        traces[key] = xy
        err = np.linalg.norm(xy-truth, axis=1)
        # Считаем квадрат расстояния на линейных отрезках между кадрами.
        d = xy-truth
        rmse = np.sqrt(np.mean((err[:-1]**2 + err[1:]**2 + (d[:-1]*d[1:]).sum(axis=1))/3))
        rows.append(dict(seed=seed, case=case, mode=key, frames=len(xy),
                         radius=None if stationary else circle_radius(xy), axis_radius=axis_radius,
                         axis_shift=float(np.max(np.linalg.norm(axis-truth, axis=1))),
                         rmse=float(rmse), end=float(err[-1]), peak=float(err.max()),
                         path=float(samples[-1]['dist']), height_error=float(np.max(abs(height-H))),
                         lost=sum(s['mode']=='2' for s in samples[1:]),
                         pred=sum(s['mode']=='1' for s in samples[1:])))
    for kind in ('plain','ortho'):
        # Одинаковые изображения должны дать один и тот же шаг до применения масштаба.
        if not stationary:
            np.testing.assert_allclose(traces[kind+'_L'], traces[kind+'_H']*poses[0, 8]/H, atol=1e-6)
    assert np.max(abs(traces['ortho_J']-traces['ortho_H'])) < .002
    return rows, {k:v.round(5).tolist() for k,v in traces.items()}


def main():
    """@brief Сборка сводки и автономного HTML. @return Ничего."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seeds', nargs='+', type=int, default=[17, 43, 89])
    parser.add_argument('--cases', nargs='+', choices=CASES, default=list(CASES))
    parser.add_argument('--html', action='store_true')
    args = parser.parse_args()
    rows, data = [], {}
    for seed in args.seeds:
        data[seed] = {}
        for case in args.cases:
            metrics, traces = measure(args.out/str(seed)/case, seed, case)
            data[seed][case] = dict(stats=metrics, traces=traces)
            rows.extend(metrics)
            field = 'peak' if case.endswith('_stop') else 'radius'
            print(seed, case, field, *(round(row[field], 3) for row in metrics),
                  'lost/pred', sum(row['lost']+row['pred'] for row in metrics))
    with (args.out/'summary.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    if args.html:
        template = Path(__file__).with_suffix('.html').read_text()
        plotly = (ROOT/'tools/vendor/plotly-2.35.2.min.js').read_text()
        html = template.replace('__PLOTLY__', plotly).replace('__DATA__', json.dumps(
            dict(fps=FPS, angles=CASES, data=data), allow_nan=False, separators=(',', ':')))
        (args.out/'index.html').write_text(html)


if __name__ == '__main__':
    main()
