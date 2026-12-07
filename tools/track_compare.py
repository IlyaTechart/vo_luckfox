#!/usr/bin/env python3
"""
@file track_compare.py
@brief Сравнение трекера vo (track.csv) с GPS полётного контроллера (бортовой gps_track.csv или внешний .bin) — интерактивная страница HTML.

Что делает:
  1. По умолчанию берёт gps_track.csv по времени приёма на плате. При явном выборе читает GPS из лога контроллера (DataFlash .bin, pymavlink) и переводит время GPS в часы платы
     через строки TIME из mav.csv (там unix-время контроллера рядом с временем vo).
  2. Берёт путь vo из track.csv (метры, оси кадра: x вправо, y вперёд) за то же время, что покрывает лог.
  3. Оси vo не совпадают с севером/востоком (камера повёрнута) — подбирает один поворот (и, отдельно, поворот +
     масштаб) так, чтобы путь vo лёг на путь GPS лучше всего (метод наименьших квадратов, «Прокруст»).
  4. Пишет HTML с графиками Plotly (библиотека tools/vendor/plotly-2.35.2.min.js встраивается в файл — без интернета) (масштаб колесом, сдвиг мышью, подсказка со временем):
     траектории сверху, путь по времени, расхождение, высота и режим трекера.

Время в подсказках: «запись m:ss» — как жёлтая строка «t» в отладочном видео; «видео m:ss» — время в плеере
video_debug.mp4 по временным меткам файла.

Запуск (нужен pymavlink — есть в tools/webui/.venv):
  tools/webui/.venv/bin/python tools/track_compare.py video/flights/007_0101_1202 "/mnt/c/.../log_44.bin" [--out f.html]
"""
import argparse, contextlib, csv, html as html_utils, io, json, math, os
from pathlib import Path
import subprocess
import numpy as np
from webui.flight_gps import board_gps_points
from webui.flight_timing import log_rows, recorded_frames

GPS_EPOCH = 315964800          ##< unix-время начала эпохи GPS (06.01.1980)
LEAP = 18                      ##< разница GPS и UTC, с (високосные секунды)


def read_gps(path):
    """@brief GPS из лога контроллера. @return массив [TimeUS c, unix c, lat, lon, alt, spd, nsats, hdop]."""
    from pymavlink import DFReader
    f = DFReader.DFReader_binary(path, zero_time_base=False)
    rows = []
    while True:
        with contextlib.redirect_stdout(io.StringIO()):      # pymavlink печатает «bad header» на каждый битый байт
            m = f.recv_msg()
        if m is None:
            break
        if m.get_type() == 'GPS' and getattr(m, 'I', 0) == 0 and m.Status >= 3:
            unix = GPS_EPOCH + m.GWk * 604800 + m.GMS / 1000.0 - LEAP
            rows.append((m.TimeUS / 1e6, unix, m.Lat, m.Lng, m.Alt, m.Spd, m.NSats, m.HDop))
    return np.array(rows)


def video_times(directory, count):
    """@brief Время кадров в плеере для новых и ранее собранных MP4."""
    for name in ('video_debug.mp4', 'video.mp4'):
        path = Path(directory) / name
        if path.is_file():
            result = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0',
                                     '-show_entries', 'packet=pts_time', '-of', 'csv=p=0', str(path)],
                                    capture_output=True, text=True)
            if result.returncode == 0 and result.stdout.strip():
                return np.array(sorted(map(float, result.stdout.split()))[:count])
    return np.arange(count) / 30


def read_flight(d):
    """@brief Файлы полёта vo. @return Трек, время начала записи и времена записанных кадров."""
    tk = list(log_rows(Path(d) / 'track.csv'))
    tr = dict(t=np.array([float(r['t']) for r in tk]), x=np.array([float(r['x_m']) for r in tk]),
              y=np.array([float(r['y_m']) for r in tk]), dist=np.array([float(r['dist_m']) for r in tk]),
              h=np.array([float(r['h_m']) for r in tk]), mode=[r['mode'] for r in tk])
    fr = list(log_rows(Path(d) / 'frames.csv'))
    recorded = (recorded_frames(Path(d), fr, index_tail=True) if (Path(d) / 'video_index.csv').is_file()
                else [r for r in fr if r['rec'] == '1'])
    rec_t = np.array([float(r['t']) for r in recorded])
    return tr, float(fr[0]['t']), rec_t


def controller_offset(d):
    """@brief Смещение Unix-времени относительно времени платы для внешнего DataFlash."""
    # unix-время контроллера рядом со временем vo — строки TIME (берём медиану разностей: задержка канала мала)
    offs = [int(r['unix_us']) / 1e6 - float(r['t']) for r in csv.DictReader(open(os.path.join(d, 'mav.csv')))
            if r['msg'] == 'TIME' and r['unix_us']]
    if not offs:
        raise SystemExit('В mav.csv нет отметок TIME для совмещения с внешним логом.')
    return float(np.median(offs))


def fit_rot(vx, vy, gx, gy, scale):
    """@brief Поворот (и масштаб) пути vo к пути GPS вокруг общей начальной точки. @return угол рад, масштаб, зеркало."""
    best = None
    for mir in (1, -1):                       # на случай, если ось кадра «перевёрнута»
        x, y = vx, vy * mir
        a = math.atan2(np.sum(x * gy - y * gx), np.sum(x * gx + y * gy))
        rx, ry = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
        s = np.sum(rx * gx + ry * gy) / max(np.sum(rx * rx + ry * ry), 1e-9) if scale else 1.0
        err = np.sum((s * rx - gx) ** 2 + (s * ry - gy) ** 2)
        if best is None or err < best[0]:
            best = (err, a, s, mir)
    return best[1], best[2], best[3]


def mmss(s):
    """@brief Секунды → «m:ss»."""
    s = max(0, int(round(s)))
    return '%d:%02d' % (s // 60, s % 60)


def write_report(out, title, summary, data, links=''):
    """@brief Собирает автономную страницу с картой, ползунком и графиками.
    @param out Выходной HTML. @param title Название полёта. @param summary Описание расчёта.
    @param data Синхронизированные ряды. @param links Дополнительные ссылки из кода генератора.
    """
    base = Path(__file__).parent
    template = (base / 'track_compare.html').read_text(encoding='utf-8')
    for key, value in [('__TITLE__', html_utils.escape(title)), ('__SUMMARY__', html_utils.escape(summary)),
                       ('__LINKS__', links),
                       ('__SEGMENT_JS__', (base / 'track_compare_segment.js').read_text(encoding='utf-8')),
                       ('__DATA__', json.dumps(data, ensure_ascii=False, allow_nan=False).replace('<', r'\u003c')),
                       ('__PLOTLY__', (base / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8'))]:
        template = template.replace(key, value)
    Path(out).write_text(template, encoding='utf-8')


def main():
    ap = argparse.ArgumentParser(description='vo track vs flight controller GPS -> interactive HTML')
    ap.add_argument('flight_dir')
    ap.add_argument('bin', nargs='?', help='внешний лог вместо gps_track.csv этого полёта')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    out = a.out or os.path.join(a.flight_dir, 'track_compare.html')

    tr, t_start, rec_t = read_flight(a.flight_dir)
    if a.bin:
        source = os.path.basename(a.bin)
        g = read_gps(a.bin)
        if len(g) < 2:
            raise SystemExit('В логе ' + source + ' недостаточно точек GPS с 3D-фиксацией.')
        gt = g[:, 1] - controller_offset(a.flight_dir)
        lat, lon = g[:, 2], g[:, 3]
        details = ['%d спутн., HDOP %.2f, %.1f м/с' % (n, hd, sp)
                   for n, hd, sp in zip(g[:, 6], g[:, 7], g[:, 5])]
    else:
        source = 'gps_track.csv'
        gps_path = os.path.join(a.flight_dir, source)
        if not os.path.isfile(gps_path):
            raise SystemExit('В папке полёта нет gps_track.csv. Выберите внешний лог контроллера.')
        points = list(board_gps_points(gps_path))
        if len(points) < 2:
            raise SystemExit('В gps_track.csv недостаточно точек GPS с 3D-фиксацией.')
        gt, lat, lon, sats = np.asarray(points).T
        details = ['%d спутн.' % n for n in sats]
    # общий интервал: и лог, и track.csv
    t0, t1 = max(gt[0], tr['t'][0]), min(gt[-1], tr['t'][-1])
    if t1 - t0 < 10:
        raise SystemExit('Недостаточно общего времени с %s (нужно 10 с). GPS %.1f–%.1f с, '
                         'VO %.1f–%.1f с по часам платы.' % (source, gt[0], gt[-1], tr['t'][0], tr['t'][-1]))
    k = (tr['t'] >= t0) & (tr['t'] <= t1)
    tt = tr['t'][k]
    if not len(tt):
        raise SystemExit('В общем интервале нет отсчётов VO.')
    vx, vy = tr['x'][k] - tr['x'][k][0], tr['y'][k] - tr['y'][k][0]
    vdist = tr['dist'][k] - tr['dist'][k][0]
    mode = [m for m, f in zip(tr['mode'], k) if f]
    # GPS в метрах (восток, север) от точки, где был аппарат в момент t0
    lat0, lon0 = np.interp(t0, gt, lat), np.interp(t0, gt, lon)
    ge = (lon - lon0) * math.pi / 180 * 6378137 * math.cos(lat0 * math.pi / 180)
    gn = (lat - lat0) * math.pi / 180 * 6378137
    gk = (gt >= t0) & (gt <= t1)
    # путь GPS: сглаживание 2 с (шум координат иначе копится в «путь»), шаг 1 с
    def smooth(x, w=2.0):
        c = np.cumsum(np.concatenate([[0], x])); i0 = np.searchsorted(gt, gt - w / 2); i1 = np.searchsorted(gt, gt + w / 2)
        return (c[i1] - c[i0]) / np.maximum(i1 - i0, 1)
    se, sn = smooth(ge), smooth(gn)
    idx = [np.argmax(gk)]
    for i in np.where(gk)[0]:
        if gt[i] - gt[idx[-1]] >= 1.0:
            idx.append(i)
    idx = np.array(idx)
    gpath_t = gt[idx]
    gpath = np.concatenate([[0], np.cumsum(np.hypot(np.diff(se[idx]), np.diff(sn[idx])))])
    gdist = np.interp(tt, gpath_t, gpath)
    # поворот vo к GPS
    gxi, gyi = np.interp(tt, gt, ge), np.interp(tt, gt, gn)
    ang, _, mir = fit_rot(vx, vy, gxi, gyi, False)
    ang2, sc2, mir2 = fit_rot(vx, vy, gxi, gyi, True)
    def apply(an, s, mi):
        x, y = vx, vy * mi
        return s * (x * math.cos(an) - y * math.sin(an)), s * (x * math.sin(an) + y * math.cos(an))
    rx, ry = apply(ang, 1.0, mir)
    sx, sy = apply(ang2, sc2, mir2)
    err1 = np.hypot(rx - gxi, ry - gyi)
    err2 = np.hypot(sx - gxi, sy - gyi)

    rec_s = lambda t: mmss(t - t_start)
    rounded = lambda values: np.round(values, 3).tolist()
    pts = video_times(a.flight_dir, len(rec_t))
    data = dict(
        t=rounded(tt - t_start), video=rounded(np.interp(tt, rec_t[:len(pts)], pts))
            if len(pts) else None,
        gt=rounded(gt[gk] - t_start), gx=rounded(ge[gk]), gy=rounded(gn[gk]),
        gps_info=[detail for detail, keep in zip(details, gk) if keep],
        px=rounded(gxi), py=rounded(gyi), rx=rounded(rx), ry=rounded(ry),
        sx=rounded(sx), sy=rounded(sy), vdist=rounded(vdist), gdist=rounded(gdist),
        diff=rounded(vdist - gdist), err1=rounded(err1), err2=rounded(err2),
        h=[round(float(h), 3) if np.isfinite(h) else None for h in tr['h'][k]], mode=mode,
    )
    # RMSE по времени, интеграл для линейной интерполяции координат GPS и VO.
    knots = np.union1d(tt, gt[(gt > tt[0]) & (gt < tt[-1])])
    ex = np.interp(knots, tt, rx) - np.interp(knots, gt, ge)
    ey = np.interp(knots, tt, ry) - np.interp(knots, gt, gn)
    sq = ex**2 + ey**2
    integral = np.sum(np.diff(knots) * (sq[:-1] + sq[1:] + ex[:-1]*ex[1:] + ey[:-1]*ey[1:]) / 3)
    data['rmse'] = float(np.sqrt(integral / (tt[-1] - tt[0]))) if len(tt) > 1 else float(err1[0])
    summ = ('Интервал: запись %s–%s (%.1f мин). Путь GPS %.1f м, vo %.1f м (vo/GPS = %.2f). '
            'Поворот vo→GPS %.0f°%s; с подбором масштаба: %.0f°, масштаб ×%.2f. '
            'Отклонение положения в конце: %.1f м (только поворот), %.1f м (поворот+масштаб).') % (
        rec_s(t0), rec_s(t1), (t1 - t0) / 60, gdist[-1], vdist[-1], vdist[-1] / max(gdist[-1], 1e-9),
        math.degrees(ang), ', зеркально' if mir < 0 else '', math.degrees(ang2), sc2, err1[-1], err2[-1])
    summ = 'Источник GPS — %s. ' % source + summ
    print(summ)
    write_report(out, Path(a.flight_dir).resolve().name, summ, data)
    print('written', out)


if __name__ == '__main__':
    main()
