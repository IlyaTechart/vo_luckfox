"""@file report.py
@brief Построить отчёты сравнения двух шагов с одними GPS, ориентацией и интервалом бортового отчёта.
"""
import argparse
import csv
import json
import sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'tools'))
from track_compare import read_flight, write_report


def board_rotation(board, tr, origin):
    """@brief Восстановить ориентацию по двум представлениям одного бортового трека и сверить каждый отсчёт."""
    idx = np.searchsorted(tr['t'], origin + board['t'][0] - .00051)
    sl = slice(idx, idx+len(board['t']))
    assert np.max(abs(tr['t'][sl]-origin-board['t'])) < .00051
    z = tr['x'][sl] + 1j*tr['y'][sl]
    z -= z[0]
    ref = np.array(board['rx']) + 1j*np.array(board['ry'])
    rot = np.exp(1j*np.angle(np.vdot(z,ref)))
    assert max(abs(z*rot-ref)) < .001
    return rot


def build(flight, board, origin, rot, out, dest, label):
    """@brief Сохранить измеренные точки VO и совместить метки начала и конца с исходным отчётом."""
    with (out/'metric.csv').open() as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r['t'])-origin for r in rows])
    a,b = board['t'][0],board['t'][-1]
    assert t[0] <= a < b <= t[-1] and np.all(np.diff(t)>0)
    times = np.r_[a,t[(t>a)&(t<b)],b]
    def series(key):
        """@brief Интерполировать числовую колонку шага на границы интервала."""
        return np.interp(times,t,[float(r[key]) for r in rows])
    def rounded(values):
        """@brief Округлить данные только для представления в HTML."""
        return np.round(values,6).tolist()
    z = series('x') + 1j*series('y')
    z = (z-z[0])*rot
    # На краях общий GPS задан позицией из исходного отчёта, внутри — его же исходными GPS-точками.
    gt = np.asarray(board['gt'])
    keep = (gt>a)&(gt<b)
    gt = np.r_[a,gt[keep],b]
    ge = np.r_[board['px'][0],np.asarray(board['gx'])[keep],board['px'][-1]]
    gn = np.r_[board['py'][0],np.asarray(board['gy'])[keep],board['py'][-1]]
    gps = np.interp(times,gt,ge) + 1j*np.interp(times,gt,gn)
    vdist = series('dist')-series('dist')[0]
    gdist = np.interp(times,board['t'],board['gdist'])
    knots = np.union1d(times,gt)
    e = np.interp(knots,times,z)-np.interp(knots,gt,ge+1j*gn)
    integral = np.sum(np.diff(knots)*(abs(e[:-1])**2+abs(e[1:])**2+(e[:-1].conj()*e[1:]).real)/3)
    rms = np.sqrt(integral/(b-a))
    scale = np.vdot(z,gps).real/np.vdot(z,z).real
    modes = ('OK','PRED','LOST')
    idx = np.searchsorted(t,times,side='right')-1
    d = dict(board,t=rounded(times),video=rounded(np.interp(times,board['t'],board['video'])),
             rx=rounded(z.real),ry=rounded(z.imag),sx=rounded(scale*z.real),sy=rounded(scale*z.imag),
             px=rounded(gps.real),py=rounded(gps.imag),gdist=rounded(gdist),vdist=rounded(vdist),
             diff=rounded(vdist-gdist),err1=rounded(abs(z-gps)),err2=rounded(abs(scale*z-gps)),rmse=float(rms),
             h=[float(rows[i]['h']) if np.isfinite(float(rows[i]['h'])) else None for i in idx],
             mode=[modes[int(rows[i]['mode'])] for i in idx])
    title = f'{flight.name} · {label}'
    note = (f'Поворот осей {np.angle(rot,deg=True):.3f}° взят из бортового отчёта. '
            'Путь рассчитан по высоте JC02 с резервом по контроллеру. Масштаб графика VO равен единице.')
    write_report(dest,title,note,d)
    print(f'{label}: GPS {gdist[-1]:.1f}, VO {vdist[-1]:.1f}, RMSE {rms:.1f}, '
          f'в конце {abs(z[-1]-gps[-1]):.1f} м.')


def main():
    """@brief Сформировать страницы обоих прогонов при одинаковом повороте."""
    parser = argparse.ArgumentParser()
    parser.add_argument('flight',type=Path)
    parser.add_argument('--board-dir',type=Path,help='Каталог с metric.csv аппаратного повтора')
    args = parser.parse_args()
    flight = args.flight
    board = json.JSONDecoder().raw_decode((flight/'track_compare.html').read_text().split('const D = ',1)[1])[0]
    tr,origin,_ = read_flight(flight)
    rot = board_rotation(board,tr,origin)
    if args.board_dir:
        build(flight,board,origin,rot,args.board_dir,flight/'board_replay_compare.html',
              'RV1106 · орто-ФК 64×36 · поворот IMU при смене опоры')
    else:
        for stride in (1,4):
            out = HERE / flight.name / str(stride)
            build(flight,board,origin,rot,out,out/'index.html',f'ПК · орто-ФК 64×36 · шаг {stride}')


if __name__ == '__main__':
    main()
