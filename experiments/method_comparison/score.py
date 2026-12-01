"""Оценка на общих метках камеры. fit использует только тренировочные CSV и GPS до 9:00."""
import argparse
import csv
import json
import math
import hashlib
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / 'results'
FLIGHT = ROOT / 'video/flights/001_0101_1203'
METHODS = ('orb', 'zncc', 'ecc', 'farneback', 'dis')
SPLIT = 3600
sys.path.insert(0, str(ROOT / 'tools'))
from webui.flight_gps import board_gps_points
from track_compare import fit_rot


def read(path):
    with path.open() as source:
        return list(csv.DictReader(line for line in source if not line.startswith('#')))


def positions(rows):
    return np.array([(float(r['x_m']), float(r['y_m'])) for r in rows])


def rotate(xy, angle, mirror=1):
    c, s = math.cos(angle), math.sin(angle)
    return xy @ np.array([[c, s], [-s * mirror, c * mirror]])


def project(t, clock, coords):
    return np.column_stack([np.interp(t, clock, v) for v in coords.T])


def reference():
    gt, lat, lon, _ = np.array(list(board_gps_points(FLIGHT / 'gps_track.csv'))).T
    board_times = np.array([float(r['t']) for r in read(FLIGHT / 'track.csv')])
    lat0 = np.interp(max(gt[0], board_times[0]), gt, lat)
    gps = 6378137 * np.column_stack([np.deg2rad(lon-lon[0])*np.cos(np.deg2rad(lat0)), np.deg2rad(lat-lat[0])])
    return gt, gps, board_times


def gps_distance(gt, gps, board_times, first, last):
    lo = np.searchsorted(gt, gt-1)
    hi = np.searchsorted(gt, gt+1)
    sums = np.vstack([np.zeros(2), np.cumsum(gps, axis=0)])
    smooth = (sums[hi] - sums[lo]) / (hi-lo)[:, None]
    keep = []
    for i in np.flatnonzero((gt >= board_times[0]) & (gt <= board_times[-1])):
        if not keep or gt[i] - gt[keep[-1]] >= 1:
            keep.append(i)
    lens = np.r_[0, np.cumsum(np.linalg.norm(np.diff(smooth[keep], axis=0), axis=1))]
    return float(np.diff(np.interp([first, last], gt[keep], lens))[0])


def score(rows, indices, transform, ref, times, ids):
    begin, end = indices
    if len(rows) <= end:
        raise ValueError('Неполный прогон')
    rows = rows[begin:end+1]
    t = times[begin:end+1]
    assert all(int(r['frame']) == n and abs(float(r['t'])-u)<1e-7 for r,n,u in zip(rows,ids[begin:end+1],t))
    xy = positions(rows)
    coords = rotate(xy-xy[0], *transform)
    gt, gps, bt = ref
    # Для подбора усечь GPS до границы, включая окно сглаживания длины.
    limit = gt<=t[-1] if end==SPLIT else np.ones(len(gt),dtype=bool)
    gt, gps = gt[limit], gps[limit]
    grid = np.union1d(t,gt[(gt>t[0]) & (gt<t[-1])])
    v = project(grid,t,coords)
    g = project(grid,gt,gps)
    g -= g[0].copy()
    diff = v-g
    a,b = diff[:-1],diff[1:]
    rmse = math.sqrt(np.sum(np.diff(grid)*np.sum(a*a+a*b+b*b,axis=1)/3)/np.ptp(grid))
    error = np.linalg.norm(diff,axis=1)
    path = np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()
    gps_path = gps_distance(gt,gps,bt,t[0],t[-1])
    ms = [float(r['ms']) for r in rows]
    lost = sum(r['mode']=='LOST' for r in rows)
    result = dict(rmse_m=rmse, finish_m=error[-1], path_m=path, gps_m=gps_path,
                  delta_m=path-gps_path, max_m=max(error), lost=lost,
                  lost_pct=100*lost/len(rows), ok=sum(r['mode']=='OK' for r in rows), count=len(rows),
                  median_ms=np.median(ms), p95_ms=np.percentile(ms,95),
                  score=0.60*rmse+0.25*error[-1]+0.15*abs(path-gps_path))
    return result, (grid,g,v,error)


def trajectory_digest(rows):
    """Отпечаток без времени вычисления, которое зависит от загрузки процессора."""
    h=hashlib.sha256()
    for row in rows:
        h.update((','.join(row[k] for k in ('frame','t','x_m','y_m','yaw_deg','mode'))+'\n').encode())
    return h.hexdigest()


def write_json(filename,data):
    (OUT/filename).write_text(json.dumps(data,indent=2,ensure_ascii=False,default=float)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage',choices=['fit','report'])
    parser.add_argument('train_dir',nargs='?',type=Path)
    args=parser.parse_args()
    base=read(OUT/'baseline.csv')
    ids=np.array([int(r['frame']) for r in base])
    times=np.array([float(r['t']) for r in base])
    assert len(base)==6816 and np.all(np.diff(times)>0)
    ref=reference()
    gt,gps,_=ref
    if args.stage=='fit':
        training=positions(base[:SPLIT+1])
        allowed=gt<=times[SPLIT]
        g=project(times[:SPLIT+1],gt[allowed],gps[allowed])
        angle,_,mirror=fit_rot(*(training-training[0]).T,*(g-g[0]).T,False)
        train={}
        for method in METHODS:
            train[method]={}
            for v in range(6):
                rows=read(args.train_dir/f'{method}-{v}.csv')
                assert len(rows)==SPLIT+1
                train[method][v]=score(rows,(0,SPLIT),(angle,mirror),ref,times,ids)[0]
                train[method][v]['trajectory_sha256']=trajectory_digest(rows)
        choice={m:min(profiles,key=lambda k:profiles[k]['score']) for m,profiles in train.items()}
        write_json('selection.json',dict(train_degrees=np.rad2deg(angle),mirror=mirror,choice=choice,training=train))
        print('Зафиксированы',choice,'поворот',np.rad2deg(angle),'отражение',mirror)
        return
    config=json.loads((OUT/'selection.json').read_text())
    train_transform=(np.deg2rad(config['train_degrees']),config['mirror'])
    # Тот же предопределённый поворот, что в предыдущем отчёте и бортовом отчёте.
    prior=json.loads((ROOT/'experiments/results/metrics.json').read_text())
    assert prior['mirror']==1
    legacy=(np.deg2rad(prior['board_rotation']-prior['initial_psi']),1)
    results={}; plots={}
    for name in ('baseline',*METHODS):
        rows=base if name=='baseline' else read(OUT/f'{name}.csv')
        assert len(rows)==len(base)
        if name!='baseline':
            selected=config['training'][name][str(config['choice'][name])]
            assert trajectory_digest(rows[:SPLIT+1])==selected['trajectory_sha256'], name
        stats={}
        for label,interval,transform in [('train',(0,SPLIT),train_transform),
                                         ('holdout',(SPLIT,len(base)-1),train_transform),
                                         ('full',(0,len(base)-1),legacy)]:
            stats[label],series=score(rows,interval,transform,ref,times,ids)
            if label=='full':
                plots[name]=series
        results[name]=stats
    assert abs(results['baseline']['full']['rmse_m']-prior['baseline']['rmse_m'])<0.01
    write_json('metrics.json',results)
    report_html(plots,times,results)
    for name,stats in results.items():
        print(name, 'полный',*(round(stats['full'][k],3) for k in ('rmse_m','finish_m','path_m','max_m','lost_pct','median_ms','p95_ms','score')),
              'контроль',*(round(stats['holdout'][k],3) for k in ('rmse_m','finish_m','path_m','score')))


def report_html(plots,times,results):
    names={'baseline':'Текущий VO','orb':'ORB','zncc':'Блочный ZNCC','ecc':'ECC','farneback':'Фарнебек','dis':'DIS'}
    colors=['#1972aa','#9056bf','#c56217','#11765d','#a73453','#516a22']
    grid,gps,_,_=plots['baseline']
    # Прореживание касается только браузера. Оценка рассчитана на всех точках.
    keep=np.unique(np.r_[np.arange(0,len(grid),3),len(grid)-1])
    vid=np.interp(grid[keep],times,np.arange(len(times))/30+420).round(2).tolist()
    def trace(x,y,name,color):
        return dict(x=x[keep].round(3).tolist(),y=y[keep].round(3).tolist(),name=name,
                    mode='lines',line=dict(color=color,width=2),customdata=vid,
                    hovertemplate='%{customdata:.1f} с<br>%{x:.2f}, %{y:.2f}')
    maps=[trace(*gps.T,'GPS','#252831')]
    errs=[]
    pt=np.interp(grid,times,np.arange(len(times))/30+420)
    for (name,(_,_,xy,e)),color in zip(plots.items(),colors):
        maps.append(trace(*xy.T,names[name],color))
        errs.append(trace(pt,e,names[name],color))
    html='''<!doctype html><html lang="ru"><meta charset="utf-8"><title>Пять методов VO и GPS</title>
<style>body{max-width:1250px;margin:2rem auto;color:#243044;font:16px system-ui}#paths{height:65vh}#errors{height:45vh}</style>
<h1>001_0101_1203 · GPS и шесть треков</h1><p>7:00–10:47,2 по плееру. Нажмите название в легенде, чтобы скрыть линию. Двойной щелчок оставит один трек.</p>
<div id="paths"></div><div id="errors"></div><script>'''
    html+=(ROOT/'tools/vendor/plotly-2.35.2.min.js').read_text()+'</script><script>'
    table='<table><thead><tr><th>Метод</th><th>RMSE, м</th><th>Финиш, м</th><th>Путь, м</th><th>VO − GPS, м</th><th>LOST, %</th></tr></thead><tbody>'
    for key,name in names.items():
        stat=results[key]['full']
        table+=f'<tr><td>{name}</td>'+''.join(f'<td>{stat[k]:.2f}</td>' for k in ('rmse_m','finish_m','path_m','delta_m','lost_pct'))+'</tr>'
    table+='</tbody></table>'
    html=html.replace('<div id="paths">',table+'<div id="paths">',1).replace('</style>','table{border-collapse:collapse}td,th{padding:6px 16px;border-bottom:1px solid #ddd;text-align:right}td:first-child{text-align:left}</style>',1)
    for div,data,x,y in [('paths',maps,'Восток, м','Север, м'),('errors',errs,'Время видео, с','Ошибка положения, м')]:
        layout=dict(xaxis=dict(title=x),yaxis=dict(title=y),margin=dict(t=25))
        if div=='paths':
            layout['yaxis']['scaleanchor']='x'
        html+=f'Plotly.newPlot("{div}",{json.dumps(data)},{json.dumps(layout)},{{responsive:true,scrollZoom:true}});\n'
    (OUT/'comparison.html').write_text(html+'</script></html>')

if __name__=='__main__':
    main()
