"""Сверить бортовые треки с GPS по времени экспозиции, отдельно до и после разрыва."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

here = Path(__file__).resolve().parent
base = here.parent / "flight008_phase_sizes"
sys.path.insert(0, str(base))
from score import error_integral, gps_positions

meta = np.loadtxt(base / "meta.txt")
meta = meta[meta[:, 2] == 1]
ids = meta[:, 0].astype(int)
assert np.array_equal(ids, np.r_[15:2971, 4500:11800])
gps_t, gps_pos = gps_positions()
sections = (ids <= 2970, ids >= 4500)
labels = {64: "Фаза 64×36", 240: "ARPS 240×135"}
charts = [{}, {}]
summary = {}

def records(name):
    with (here / name).open() as stream:
        data = list(csv.DictReader(stream))
    assert np.array_equal([int(r["id"]) for r in data], ids)
    return data

for width, label in labels.items():
    track = records(f"track{width}.csv")
    timing = records(f"time{width}.csv")
    t = np.array([float(r["t"]) for r in track])
    assert np.allclose(t, meta[:,1], rtol=0, atol=2.e-8)
    xy = np.array([complex(float(r["x"]),float(r["y"])) for r in track])
    path = np.array([float(r["dist"]) for r in track])
    assert np.isfinite(xy).all() and np.isfinite(path).all()
    ms = np.array([float(r["tracker_ms"]) for r in timing])
    stats = {"ms_mean": ms.mean(), "ms_p95": np.percentile(ms,95),
             "over_frame_budget_pct": 100*np.mean(ms>1000/30), "sections": []}
    duration = integral = 0.
    for i, mask in enumerate(sections):
        times = t[mask]
        assert gps_t[0] <= times[0] < times[-1] <= gps_t[-1]
        clock = np.union1d(times, gps_t[(gps_t>times[0]) & (gps_t<times[-1])])
        gps = np.interp(clock,gps_t,gps_pos)
        gps -= gps[0]
        angle = meta[mask][0,6]
        vo = np.interp(clock,times,xy[mask]) * np.exp(-1j*np.deg2rad(angle))
        vo -= vo[0]
        dist = path[mask][-1]-path[mask][0]
        assert abs(dist-abs(np.diff(vo)).sum()) < .001
        seconds = clock[-1]-clock[0]
        sq = error_integral(clock,vo-gps)
        # Целые секунды по часам камеры. Сравниваем результирующий вектор за секунду.
        bins = np.arange(clock[0], clock[-1], 1.)
        step_gps = np.abs(np.diff(np.interp(bins, clock, gps)))
        step_vo = np.abs(np.diff(np.interp(bins, clock, vo)))
        moving = step_gps >= 2
        stats["sections"].append(dict(moving_seconds=int(sum(moving)),
                                     missed_seconds=int(sum(moving & (step_vo < .2))),
                                     gps_m=abs(np.diff(gps)).sum(), gps_end_from_start_m=abs(gps[-1]),
                                     stationary_rmse_m=np.sqrt(error_integral(clock,gps)/seconds), path_m=dist,
                                     rmse_m=np.sqrt(sq/seconds), end_m=abs(vo[-1]-gps[-1])))
        duration += seconds
        integral += sq
        charts[i].update({"GPS":gps,label:vo})
    stats.update(path_m=sum(s["path_m"] for s in stats["sections"]), rmse_m=np.sqrt(integral/duration))
    summary[width] = stats

(here/"metrics.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
report = here.parents[1] / "docs/research/flight008_arps.html"
parts = ['<!doctype html><html lang="ru"><meta charset="utf-8"><title>008 · ARPS и фазовая корреляция</title>',
         '<style>body{max-width:1080px;margin:2rem auto;padding:0 1rem;color:#142b42;font:16px system-ui} .plot{height:68vh} table{border-collapse:collapse} th,td{text-align:right;padding:.4rem .8rem;border-bottom:1px solid #d9e0e4}</style>',
         '<script src="../../tools/vendor/plotly-2.35.2.min.js"></script><h1>Полёт 008 · ARPS и фазовая корреляция</h1>',
         '<p>Общий старт каждого участка. Курс взят с полётного контроллера, масштаб — из записанных высот. GPS использован для оценки. Время измерено на RV1106 после уменьшения кадра на ПК.</p>',
         '<table><tr><th>Трекер</th><th>Путь, м</th><th>RMSE, м</th><th>Среднее, мс</th><th>95-й процентиль, мс</th></tr>']
for w, s in summary.items():
    parts.append(f'<tr><td>{labels[w]}</td><td>{s["path_m"]:.1f}</td><td>{s["rmse_m"]:.1f}</td><td>{s["ms_mean"]:.2f}</td><td>{s["ms_p95"]:.2f}</td></tr>')
parts.append('</table>')
for i, title in enumerate(("0:00,5–1:39,0","2:30,0–6:33,3")):
    parts.append(f'<h2>Видео {title}</h2><div class="plot" id="p{i}"></div>')
    section = summary[64]["sections"][i]
    parts.append(f'<p>GPS прошёл {section["gps_m"]:.1f} м. Финиш в {section["gps_end_from_start_m"]:.1f} м от старта. '
                 f'Если всё время стоять в начале участка, RMSE составит {section["stationary_rmse_m"]:.1f} м.</p>')
    traces = [dict(name=name,x=xy.real.round(2).tolist(),y=xy.imag.round(2).tolist(),mode="lines",
                   line=dict(color=color)) for (name,xy),color in zip(charts[i].items(),("#202f48","#176aa7","#c65412"))]
    layout = dict(xaxis=dict(title="Восток, м"),yaxis=dict(title="Север, м",scaleanchor="x",scaleratio=1),margin=dict(t=20),legend=dict(orientation="h"))
    parts.append(f'<script>Plotly.newPlot("p{i}",{json.dumps(traces,ensure_ascii=False)},{json.dumps(layout,ensure_ascii=False)},{{responsive:true,scrollZoom:true}})</script>')
report.write_text("\n".join(parts)+"</html>\n")
