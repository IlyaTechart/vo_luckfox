"""Сравнение двух бортовых траекторий с GPS на совпадающих интервалах экспозиции."""
import csv
import json
from pathlib import Path

import numpy as np
from metadata import here, rows


def read_board(name):
    with (here / name).open() as stream:
        return list(csv.DictReader(stream))


def gps_positions():
    fixes = [r for r in rows("gps_track.csv") if int(r["fix"]) >= 3]
    times = np.array([float(r["t"]) for r in fixes])
    lat, lon = np.radians([[float(r[k]) for r in fixes] for k in ("lat", "lon")])
    east = (lon - lon[0]) * np.cos(lat[0])
    north = lat - lat[0]
    assert np.all(np.isfinite(east + north)) and np.all((0 < np.diff(times)) & (np.diff(times) < 2))
    return times, 6378137 * (east + 1j * north)


def error_integral(t, residual):
    """Точный интеграл квадрата расстояния для кусочно-линейных координат."""
    a, b = residual[:-1], residual[1:]
    return np.dot(np.diff(t), (abs(a)**2 + (a * b.conj()).real + abs(b)**2) / 3)


def collect():
    meta = np.loadtxt(here / "meta.txt")
    meta = meta[meta[:, 2] == 1]
    ids = meta[:, 0].astype(int)
    assert (ids == np.r_[15:2971, 4500:11800]).all()
    clocks, locations = gps_positions()
    tracks, stats = {}, {}
    for width in (64, 128):
        data = read_board(f"track{width}.csv")
        timing = read_board(f"time{width}.csv")
        for records in (data, timing):
            assert [int(r["id"]) for r in records] == list(ids)
        assert np.allclose([float(r["t"]) for r in data], meta[:, 1], rtol=0, atol=2e-8)
        positions = np.array([complex(float(r["x"]), float(r["y"])) for r in data])
        distances = np.array([float(r["dist"]) for r in data])
        modes = np.array([int(r["mode"]) for r in data])
        assert np.isfinite(positions).all() and np.isfinite(distances).all()
        ms = np.array([float(r["tracker_ms"]) for r in timing])
        assert (ms >= 0).all() and np.isfinite(ms).all()
        tracks[width] = (positions, distances, modes)
        stats[width] = dict(ok=int(sum(modes == 0)), frames=len(ids), ms_mean=ms.mean(),
                            ms_p95=np.percentile(ms, 95), over_33_pct=100*np.mean(ms > 1000/30),
                            path_m=0., squared_error_integral=0., anchored_integral=0.)

    sections = []
    plots = []
    offset = {64: 0j, 128: 0j}
    for mask in (ids <= 2970, ids >= 4500):
        stamps, section_ids = meta[mask, 1], ids[mask]
        duration = stamps[-1] - stamps[0]
        first = np.flatnonzero(mask)[0]
        assert meta[first, 3] == 1 and clocks[0] <= stamps[0] < stamps[-1] <= clocks[-1]
        rotation = np.exp(-1j * np.deg2rad(meta[first, 6]))
        grid = np.union1d(stamps, clocks[(clocks > stamps[0]) & (clocks < stamps[-1])])
        gps = np.interp(grid, clocks, locations)
        gps -= gps[0]
        gps_len = abs(np.diff(gps)).sum()
        section = dict(video_start=section_ids[0]/30, video_end=section_ids[-1]/30,
                       elapsed_s=duration, frames=len(section_ids), gps_m=gps_len, vo={})
        curves = {"GPS": gps}
        for width, (positions, distances, modes) in tracks.items():
            curve = np.interp(grid, stamps, positions[mask] * rotation)
            curve -= curve[0]
            path = distances[mask][-1] - distances[mask][0]
            assert abs(abs(np.diff(curve)).sum() - path) < .001
            residual = curve - gps
            individual = error_integral(grid, residual)
            total = stats[width]
            total["path_m"] += path
            total["anchored_integral"] += individual
            total["squared_error_integral"] += error_integral(grid, residual + offset[width])
            offset[width] += residual[-1]
            section["vo"][width] = dict(path_m=path, rmse_m=np.sqrt(individual / duration),
                                        end_m=abs(residual[-1]), ok=int(sum(modes[mask] == 0)))
            curves[f"{width}×{width*9//16}"] = curve
        sections.append(section)
        plots.append((grid, np.interp(grid, stamps, section_ids)/30, curves))

    duration = sum(s["elapsed_s"] for s in sections)
    for width, total in stats.items():
        total["rmse_m"] = np.sqrt(total.pop("squared_error_integral") / duration)
        total["rmse_reset_m"] = np.sqrt(total.pop("anchored_integral") / duration)
        total["end_m"] = abs(offset[width])
    return dict(gps_m=sum(s["gps_m"] for s in sections), elapsed_s=duration,
                vo=stats, sections=sections), plots


def write_report(stats, plots):
    """Сохраняет интерактивные траектории каждого участка в автономном HTML."""
    definitions = {"GPS": "#202e42", "64×36": "#0072b2", "128×72": "#cc551a"}
    report = here.parents[1] / "docs/research/flight008_phase_sizes.html"
    library = (here.parents[1] / "tools/vendor/plotly-2.35.2.min.js").read_text()
    parts = ['<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Полёт 008 · Размер кадра VO</title>',
             '<style>body{font:16px system-ui;color:#182536;max-width:1200px;margin:2rem auto;padding:0 1rem}td,th{padding:.55rem;text-align:right;border-bottom:1px solid #ccd3db}th:first-child,td:first-child{text-align:left}.scroll{overflow:auto}.plot{height:65vh;min-height:410px}small{color:#536777}</style>',
             '<h1>Полёт 008 · GPS и фазовая одометрия на RV1106</h1>',
             '<p>Из записи исключён интервал 1:39–2:30. Путь суммируется по двум участкам. В общем RMSE и расхождении на финише сохраняется ошибка первого участка. GPS используется только для оценки. Курс на старте каждого участка взят с полётного контроллера.</p>',
             '<div class="scroll"><table><tr><th>Источник</th><th>Путь, м</th><th>VO − GPS, м</th><th>RMSE, м</th><th>На финише, м</th><th>Кадры OK</th><th>Трекер, мс/кадр</th></tr>',
             f'<tr><td>GPS</td><td>{stats["gps_m"]:.1f}</td><td>—</td><td>—</td><td>—</td><td>—</td><td>—</td></tr>']
    for width, r in stats["vo"].items():
        parts.append(f'<tr><td>{width}×{width*9//16}</td><td>{r["path_m"]:.1f}</td><td>{r["path_m"]-stats["gps_m"]:+.1f}</td><td>{r["rmse_m"]:.1f}</td><td>{r["end_m"]:.1f}</td><td>{100*r["ok"]/r["frames"]:.1f}%</td><td>{r["ms_mean"]:.1f}</td></tr>')
    parts.extend(['</table></div><p><small>Плата выполнила уменьшение на RGA и оба прогона VO. Время трекера приведено без передачи по USB и подготовки кадра. При воспроизведении трекер получил все сохранённые кадры с подходящими метками.</small></p>',
                  '<script>' + library + '</script>'])
    for i, ((t, video, curves), title) in enumerate(zip(plots, ("0:00,5–1:39,0", "2:30,0–6:33,3"))):
        parts.append(f'<h2>Видео {title}</h2><p>Общий старт участка в (0, 0). Восток вправо, север вверх.</p><div class="plot" id="plot{i}"></div>')
        section = stats["sections"][i]
        parts.append(f'<p>GPS прошёл {section["gps_m"]:.1f} м. '
                     + ' · '.join(f'{width}×{width*9//16} — путь {r["path_m"]:.1f} м, '
                                  f'RMSE {r["rmse_m"]:.1f} м, на финише {r["end_m"]:.1f} м'
                                  for width, r in section["vo"].items()) + '</p>')
        traces = []
        for name, curve in curves.items():
            traces.append(dict(name=name, mode="lines", x=curve.real.round(3).tolist(), y=curve.imag.round(3).tolist(),
                               customdata=video.round(2).tolist(), line=dict(color=definitions[name], width=2),
                               hovertemplate="Видео %{customdata:.2f} с<br>Восток %{x:.1f} м<br>Север %{y:.1f} м<extra>%{fullData.name}</extra>"))
        layout = dict(xaxis=dict(title="Восток, м", constrain="domain"), yaxis=dict(title="Север, м", scaleanchor="x", scaleratio=1),
                      margin=dict(l=65,r=15,t=45,b=50), legend=dict(orientation="h", y=1.1), dragmode="pan")
        parts.append(f'<script>Plotly.newPlot("plot{i}",{json.dumps(traces,ensure_ascii=False,allow_nan=False)},{json.dumps(layout,ensure_ascii=False)},{{responsive:true,scrollZoom:true,displaylogo:false}})</script>')
    report.write_text('\n'.join(parts) + '</html>\n')
    return report


if __name__ == "__main__":
    stats, plots = collect()
    output = json.dumps(stats, indent=2, allow_nan=False)
    (here / "metrics.json").write_text(output + "\n")
    print(output, write_report(stats, plots))
