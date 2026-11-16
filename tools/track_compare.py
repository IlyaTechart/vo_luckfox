#!/usr/bin/env python3
"""
@file track_compare.py
@brief Сравнение трекера vo (track.csv) с GPS полётного контроллера (его лог .bin) — интерактивная страница HTML.

Что делает:
  1. Читает GPS из лога контроллера (DataFlash .bin, pymavlink) и переводит время GPS в часы платы
     через строки TIME из mav.csv (там unix-время контроллера рядом с временем vo).
  2. Берёт путь vo из track.csv (метры, оси кадра: x вправо, y вперёд) за то же время, что покрывает лог.
  3. Оси vo не совпадают с севером/востоком (камера повёрнута) — подбирает один поворот (и, отдельно, поворот +
     масштаб) так, чтобы путь vo лёг на путь GPS лучше всего (метод наименьших квадратов, «Прокруст»).
  4. Пишет HTML с графиками Plotly (библиотека tools/vendor/plotly-2.35.2.min.js встраивается в файл — без интернета) (масштаб колесом, сдвиг мышью, подсказка со временем):
     траектории сверху, путь по времени, расхождение, высота и режим трекера.

Время в подсказках: «запись m:ss» — как жёлтая строка «t» в отладочном видео; «видео m:ss» — время в плеере
video_debug.mp4 (оно идёт 30 к/с, а плата писала меньше, поэтому времена различаются).

Запуск (нужен pymavlink — есть в tools/webui/.venv):
  tools/webui/.venv/bin/python tools/track_compare.py video/flights/007_0101_1202 "/mnt/c/.../log_44.bin" [--out f.html]
"""
import argparse, contextlib, csv, io, json, math, os
import numpy as np
from pymavlink import DFReader

GPS_EPOCH = 315964800          ##< unix-время начала эпохи GPS (06.01.1980)
LEAP = 18                      ##< разница GPS и UTC, с (високосные секунды)


def read_gps(path):
    """@brief GPS из лога контроллера. @return массив [TimeUS c, unix c, lat, lon, alt, spd, nsats, hdop]."""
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


def read_flight(d):
    """@brief Файлы полёта vo. @return track (t, x, y, dist, h, mode), смещение unix−t_vo, t начала записи, rec-кадры."""
    tk = list(csv.DictReader(l for l in open(os.path.join(d, 'track.csv')) if not l.startswith('#')))
    tr = dict(t=np.array([float(r['t']) for r in tk]), x=np.array([float(r['x_m']) for r in tk]),
              y=np.array([float(r['y_m']) for r in tk]), dist=np.array([float(r['dist_m']) for r in tk]),
              h=np.array([float(r['h_m']) for r in tk]), mode=[r['mode'] for r in tk])
    # unix-время контроллера рядом со временем vo — строки TIME (берём медиану разностей: задержка канала мала)
    offs = [int(r['unix_us']) / 1e6 - float(r['t']) for r in csv.DictReader(open(os.path.join(d, 'mav.csv')))
            if r['msg'] == 'TIME' and r['unix_us']]
    if not offs:
        raise SystemExit('mav.csv has no TIME rows - cannot align clocks')
    fr = list(csv.DictReader(open(os.path.join(d, 'frames.csv'))))
    rec_t = np.array([float(r['t']) for r in fr if r['rec'] == '1'])     # время каждого кадра, попавшего в видео
    return tr, float(np.median(offs)), float(fr[0]['t']), rec_t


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


def main():
    ap = argparse.ArgumentParser(description='vo track vs flight controller GPS -> interactive HTML')
    ap.add_argument('flight_dir')
    ap.add_argument('bin')
    ap.add_argument('--out', default=None)
    a = ap.parse_args()
    out = a.out or os.path.join(a.flight_dir, 'track_compare.html')

    g = read_gps(a.bin)
    if len(g) == 0:
        raise SystemExit('no GPS with 3D fix in ' + a.bin)
    tr, off, t_start, rec_t = read_flight(a.flight_dir)
    gt = g[:, 1] - off                                   # время GPS по часам vo
    # общий интервал: и лог, и track.csv
    t0, t1 = max(gt[0], tr['t'][0]), min(gt[-1], tr['t'][-1])
    if t1 - t0 < 10:
        raise SystemExit('this controller log does not overlap the flight in time (GPS %d..%d s, flight %d..%d s '
                         'on the vo clock) - pick another .bin' % (gt[0], gt[-1], tr['t'][0], tr['t'][-1]))
    k = (tr['t'] >= t0) & (tr['t'] <= t1)
    tt = tr['t'][k]
    vx, vy = tr['x'][k] - tr['x'][k][0], tr['y'][k] - tr['y'][k][0]
    vdist = tr['dist'][k] - tr['dist'][k][0]
    mode = [m for m, f in zip(tr['mode'], k) if f]
    # GPS в метрах (восток, север) от точки, где был аппарат в момент t0
    lat0, lon0 = np.interp(t0, gt, g[:, 2]), np.interp(t0, gt, g[:, 3])
    ge = (g[:, 3] - lon0) * math.pi / 180 * 6378137 * math.cos(lat0 * math.pi / 180)
    gn = (g[:, 2] - lat0) * math.pi / 180 * 6378137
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

    rec_s = lambda t: mmss(t - t_start)                                          # «запись» — как в видео (жёлтая строка)
    vid_s = lambda t: mmss(np.searchsorted(rec_t, t) / 30.0)                     # «видео» — время в плеере
    vlab = ['запись %s | видео %s | vo %s<br>путь vo %.1f м, GPS %.1f м | H %.1f м' %
            (rec_s(t), vid_s(t), m, d, gd, h) for t, m, d, gd, h in zip(tt, mode, vdist, gdist, tr['h'][k])]
    glab = ['запись %s | видео %s<br>GPS: %d спутн., HDOP %.2f, %.1f м/с' % (rec_s(t), vid_s(t), n, hd, sp)
            for t, n, hd, sp in zip(gt[gk], g[gk, 6], g[gk, 7], g[gk, 5])]
    # метки времени каждые 30 с и «связки» одинакового времени между путями — каждые 10 с
    marks = np.arange(math.ceil(t0 / 10) * 10, t1, 10.0)
    link_x, link_y, mark_gx, mark_gy, mark_vx, mark_vy, mark_txt = [], [], [], [], [], [], []
    for t in marks:
        px, py = np.interp(t, gt, ge), np.interp(t, gt, gn)
        qx, qy = np.interp(t, tt, rx), np.interp(t, tt, ry)
        link_x += [px, qx, None]; link_y += [py, qy, None]
        if int(round(t)) % 30 == 0:
            mark_gx.append(px); mark_gy.append(py); mark_vx.append(qx); mark_vy.append(qy); mark_txt.append(rec_s(t))
    col = {'OK': '#1a7f37', 'PRED': '#d4a017', 'LOST': '#cf222e'}
    L = lambda a: [round(float(v), 3) for v in a]
    tr_rel = [round(float(t - t_start), 2) for t in tt]
    data = dict(
        gx=L(ge[gk]), gy=L(gn[gk]), glab=glab,
        rx=L(rx), ry=L(ry), sx=L(sx), sy=L(sy), vlab=vlab, vcol=[col[m] for m in mode],
        lx=[None if v is None else round(float(v), 3) for v in link_x], ly=[None if v is None else round(float(v), 3) for v in link_y],
        mgx=L(mark_gx), mgy=L(mark_gy), mvx=L(mark_vx), mvy=L(mark_vy), mtxt=mark_txt,
        t=tr_rel, tlab=[rec_s(t) for t in tt], vdist=L(vdist), gdist=L(gdist), diff=L(vdist - gdist),
        err1=L(err1), err2=L(err2), h=L(tr['h'][k]), mode=mode,
    )
    summ = ('Интервал: запись %s–%s (%.1f мин). Путь GPS %.1f м, vo %.1f м (vo/GPS = %.2f). '
            'Поворот vo→GPS %.0f°%s; с подбором масштаба: %.0f°, масштаб ×%.2f. '
            'Отклонение положения в конце: %.1f м (только поворот), %.1f м (поворот+масштаб).') % (
        rec_s(t0), rec_s(t1), (t1 - t0) / 60, gdist[-1], vdist[-1], vdist[-1] / max(gdist[-1], 1e-9),
        math.degrees(ang), ', зеркально' if mir < 0 else '', math.degrees(ang2), sc2, err1[-1], err2[-1])
    print(summ)
    # Plotly встраиваем в файл целиком (~4,5 МБ): страница открывается без интернета (в поле)
    plotly = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vendor', 'plotly-2.35.2.min.js'), encoding='utf-8').read()
    html = TEMPLATE.replace('__TITLE__', os.path.basename(os.path.normpath(a.flight_dir))).replace('__SUMMARY__', summ) \
                   .replace('__DATA__', json.dumps(data, ensure_ascii=False)).replace('__PLOTLY__', plotly)
    open(out, 'w', encoding='utf-8').write(html)
    print('written', out)


TEMPLATE = r'''<!doctype html>
<html lang="ru"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Трекер vo и GPS</title>
<script>__PLOTLY__</script>
<style>
 :root { --bg:#ffffff; --fg:#1f2328; --muted:#59636e; --grid:#e6e8eb; }
 @media (prefers-color-scheme: dark) { :root { --bg:#0d1117; --fg:#e6edf3; --muted:#9198a1; --grid:#30363d; } }
 body { background:var(--bg); color:var(--fg); font:14px/1.45 system-ui, sans-serif; margin:0; padding:16px; }
 h1 { font-size:20px; margin:0 0 6px; } p { color:var(--muted); margin:4px 0 12px; max-width:1100px; }
 .plot { width:100%; } #map { height:720px; } .ts { height:340px; }
</style></head><body>
<h1>Полёт __TITLE__: трекер vo и GPS контроллера</h1>
<p>__SUMMARY__</p>
<p>Колесо мыши — масштаб, перетаскивание — сдвиг, двойной щелчок — вернуть. Щелчок по легенде скрывает линию.
Серые чёрточки соединяют точки vo и GPS в один и тот же момент (каждые 10 с), подписи — время записи (как «t» в
отладочном видео). Цвет точек vo: зелёный OK, жёлтый PRED, красный LOST.</p>
<div id="map" class="plot"></div>
<div id="dist" class="plot ts"></div>
<div id="err" class="plot ts"></div>
<div id="alt" class="plot ts"></div>
<script>
const D = __DATA__;
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const base = () => ({ paper_bgcolor: css('--bg'), plot_bgcolor: css('--bg'), font: { color: css('--fg') },
  margin: { l: 60, r: 50, t: 40, b: 90 }, legend: { orientation: 'h', y: -0.22 }, hovermode: 'closest' });
const ax = t => ({ title: t, gridcolor: css('--grid'), zerolinecolor: css('--grid') });
const cfg = { scrollZoom: true, displaylogo: false, responsive: true };
Plotly.newPlot('map', [
  { x: D.lx, y: D.ly, mode: 'lines', line: { color: '#8c959f', width: 1 }, name: 'один момент (10 с)', hoverinfo: 'skip' },
  { x: D.gx, y: D.gy, mode: 'lines', line: { color: '#0969da', width: 3 }, name: 'GPS контроллера', text: D.glab, hovertemplate: '%{text}<extra>GPS</extra>' },
  { x: D.rx, y: D.ry, mode: 'lines+markers', line: { color: '#8250df', width: 1.5 }, marker: { size: 4, color: D.vcol },
    name: 'vo (повёрнут)', text: D.vlab, hovertemplate: '%{text}<extra>vo</extra>' },
  { x: D.sx, y: D.sy, mode: 'lines', line: { color: '#bf8700', width: 1.5, dash: 'dot' }, name: 'vo (поворот + масштаб)',
    text: D.vlab, hovertemplate: '%{text}<extra>vo×</extra>', visible: 'legendonly' },
  { x: D.mgx, y: D.mgy, mode: 'markers+text', text: D.mtxt, textposition: 'top center', marker: { color: '#0969da', size: 8 },
    name: 'время на GPS', hoverinfo: 'skip' },
  { x: D.mvx, y: D.mvy, mode: 'markers+text', text: D.mtxt, textposition: 'bottom center', marker: { color: '#8250df', size: 8, symbol: 'diamond' },
    name: 'время на vo', hoverinfo: 'skip' },
], Object.assign(base(), { title: 'Траектории сверху (восток → x, север → y), метры',
  xaxis: ax('восток, м'), yaxis: Object.assign(ax('север, м'), { scaleanchor: 'x', scaleratio: 1 }) }), cfg);
// подписи времени «м:сс» каждые 30 с — как жёлтая строка «t» в отладочном видео
const tv = []; for (let v = Math.ceil(D.t[0] / 30) * 30; v <= D.t[D.t.length - 1]; v += 30) tv.push(v);
const tt = tv.map(v => Math.floor(v / 60) + ':' + String(v % 60).padStart(2, '0'));
const ts = (id, traces, title, ytitle) => Plotly.newPlot(id, traces, Object.assign(base(), { title,
  xaxis: Object.assign(ax('время записи, м:сс'), { tickvals: tv, ticktext: tt }), yaxis: ax(ytitle), hovermode: 'x unified' }), cfg);
const tl = { customdata: D.tlab, hovertemplate: '%{y:.1f}  (запись %{customdata})' };
ts('dist', [
  Object.assign({ x: D.t, y: D.gdist, mode: 'lines', line: { color: '#0969da', width: 2 }, name: 'путь GPS' }, tl),
  Object.assign({ x: D.t, y: D.vdist, mode: 'lines', line: { color: '#8250df', width: 2 }, name: 'путь vo' }, tl),
], 'Пройденный путь по времени', 'м');
ts('err', [
  Object.assign({ x: D.t, y: D.diff, mode: 'lines', line: { color: '#cf222e', width: 2 }, name: 'путь vo − путь GPS' }, tl),
  Object.assign({ x: D.t, y: D.err1, mode: 'lines', line: { color: '#8250df', width: 1.5 }, name: 'расстояние vo↔GPS (поворот)' }, tl),
  Object.assign({ x: D.t, y: D.err2, mode: 'lines', line: { color: '#bf8700', width: 1.5, dash: 'dot' }, name: 'расстояние vo↔GPS (поворот+масштаб)', visible: 'legendonly' }, tl),
], 'Расхождение', 'м');
const mnum = { OK: 2, PRED: 1, LOST: 0 };
ts('alt', [
  Object.assign({ x: D.t, y: D.h, mode: 'lines', line: { color: '#1a7f37', width: 2 }, name: 'высота H (для метров vo)' }, tl),
  { x: D.t, y: D.mode.map(m => mnum[m]), yaxis: 'y2', mode: 'markers', marker: { size: 3, color: D.vcol }, name: 'режим vo',
    customdata: D.mode, hovertemplate: '%{customdata}<extra></extra>' },
], 'Высота и режим трекера', 'м');
Plotly.relayout('alt', { yaxis2: { overlaying: 'y', side: 'right', range: [-0.5, 2.5], tickvals: [0, 1, 2], ticktext: ['LOST', 'PRED', 'OK'], showgrid: false } });
// масштаб по времени — общий для трёх нижних графиков
const sync = ['dist', 'err', 'alt']; let busy = false;
sync.forEach(id => document.getElementById(id).on('plotly_relayout', ev => {
  if (busy) return; const r = ev['xaxis.range[0]'] !== undefined ? [ev['xaxis.range[0]'], ev['xaxis.range[1]']] : (ev['xaxis.autorange'] ? null : undefined);
  if (r === undefined) return; busy = true;
  Promise.all(sync.filter(o => o !== id).map(o => Plotly.relayout(o, r ? { 'xaxis.range': r } : { 'xaxis.autorange': true }))).then(() => busy = false);
}));
</script></body></html>
'''

if __name__ == '__main__':
    main()
