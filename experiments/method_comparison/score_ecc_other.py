"""@file score_ecc_other.py
@brief Позиционные ошибки и графики независимой проверки ECC без подбора курса или высоты."""
import json
import math
from pathlib import Path
import numpy as np
from ecc_other_flights import ROOT, OUT, gps_rows, log_rows, recorded_frames
from score import positions, project, rotate


def distance(xy):
    """@brief Длина ломаной в метрах по всем её вершинам."""
    return np.linalg.norm(np.diff(xy, axis=0),axis=1).sum()


def sampled_distance(clock, points, seconds):
    """@brief Сгладить координаты в окне ±1 с на метках GPS и измерить длину с шагом 1 с."""
    sums=np.vstack([np.zeros(2),np.cumsum(points,axis=0)])
    left,right=np.searchsorted(clock,clock-1),np.searchsorted(clock,clock+1,side='right')
    smooth=(sums[right]-sums[left])/(right-left)[:,None]
    return distance(project(seconds,clock,smooth))


def assess(folder):
    """@brief Сравнить обе оценки на всех общих интервалах и возвратить метрики и линии графика."""
    name, start = folder.name.rsplit('_',1)
    flight = ROOT/'video/flights'/name
    gps = np.array(gps_rows(flight))
    gt = gps[:,0]
    if np.any(np.diff(gt)<=0):
        raise ValueError('Немонотонные часы GPS')
    xy = np.deg2rad(gps[:,[2,1]]-gps[0,[2,1]])*6378137.
    xy[:,0] *= math.cos(math.radians(gps[0,1]))
    f = recorded_frames(flight,list(log_rows(flight/'frames.csv')),index_tail=True)
    src = list(log_rows(folder/'baseline.csv'))
    t = np.array([float(r['t']) for r in src])
    angle = -math.radians(float(f[int(start)]['yaw_deg']))
    gps_origin = None
    segments = []
    gps_path = 0.
    gps_line = []
    for inds in np.split(np.arange(len(gt)),np.flatnonzero(np.diff(gt)>.6)+1):
        lo,hi = max(t[0],gt[inds[0]]),min(t[-1],gt[inds[-1]])
        if lo>=hi:
            continue
        clock,points=gt[inds],xy[inds]
        if gps_origin is None:
            gps_origin = project([lo],clock,points)[0]
        points = points-gps_origin
        sample_clock=np.unique(np.r_[lo,clock[(clock>lo)&(clock<hi)],hi])
        seconds=np.r_[np.arange(lo,hi,1.),hi]
        gps_path+=sampled_distance(sample_clock,project(sample_clock,clock,points),seconds)
        grid=np.union1d(sample_clock,t[(t>lo)&(t<hi)])
        segments.append((grid,project(grid,clock,points),seconds,sample_clock))
        gps_line.extend(project(seconds,clock,points).round(3).tolist()+[None])
    if not segments:
        raise ValueError('Нет GPS у границы участка')
    duration=sum(np.ptp(grid) for grid,_,_,_ in segments)
    result=dict(flight=name,first=int(start),last=int(start)+len(t)-1,frames=len(t),
                t_start=segments[0][0][0],t_end=segments[-1][0][-1],coverage_s=duration,gps_m=gps_path,rotation_deg=math.degrees(angle))
    lines={'GPS':gps_line}
    for key in ('baseline','ecc'):
        rows=list(log_rows(folder/f'{key}.csv'))
        if len(rows)!=len(t) or not np.array_equal(t,[float(r['t']) for r in rows]):
            raise ValueError('Разные кадры')
        offset=project([segments[0][0][0]],t,positions(rows))[0]
        path=rotate(positions(rows)-offset,angle)
        total=length=sampled=0.
        line=[]
        for grid,g,seconds,sample_clock in segments:
            v=project(grid,t,path)
            delta=v-g
            a,b=delta[:-1],delta[1:]
            total+=np.sum(np.diff(grid)*np.sum(a*a+a*b+b*b,axis=1))/3
            length+=distance(v)
            sampled+=sampled_distance(sample_clock,project(sample_clock,t,path),seconds)
            line.extend(project(seconds,t,path).round(3).tolist()+[None])
        result[key]=dict(rmse_m=math.sqrt(total/duration),finish_m=np.linalg.norm(delta[-1]),
                         path_m=length,matched_path_m=sampled,lost_pct=100*sum(r['mode']=='LOST' for r in rows)/len(rows),
                         klt=sum(r.get('algorithm')=='klt' for r in rows))
        lines[key]=line
    return result,lines


def main():
    """@brief Сохранить таблицу результатов и интерактивное наложение в одинаковом масштабе по осям."""
    results,charts=[],[]
    for folder in sorted((p for p in OUT.iterdir() if p.is_dir()), key=lambda p: (p.name.rsplit('_',1)[0],int(p.name.rsplit('_',1)[1]))):
        result,lines=assess(folder)
        results.append(result)
        charts.append([folder.name,lines])
    (OUT/'metrics.json').write_text(json.dumps(results,indent=2)+'\n')
    page='''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Сравнение ECC и VO с GPS</title><style>body{font:16px system-ui;margin:2vh 5vw;color:#183449}
main{max-width:1200px;margin:auto}select{font:inherit;padding:.4em}#plot{height:73vh}</style>
<main><h1>Траектории GPS, VO и ECC</h1><label>Полёт и участок <select id="choice"></select></label><p id="summary"></p>
<div id="plot"></div></main><script src="../../../tools/vendor/plotly-2.35.2.min.js"></script><script>
const charts=CHARTS, metrics=METRICS, names={GPS:'GPS',baseline:'Текущий VO',ecc:'ECC'};
const menu=document.getElementById('choice');
charts.forEach(([k],i)=>menu.add(new Option(k.slice(0,13)+' · кадры '+metrics[i].first+'–'+metrics[i].last,i)));
function draw(){const i=Number(menu.value),m=metrics[i];document.getElementById('summary').textContent=
'RMSE текущего VO '+m.baseline.rmse_m.toFixed(1)+' м · ECC '+m.ecc.rmse_m.toFixed(1)+' м · путь GPS '+m.gps_m.toFixed(1)+' м';
Plotly.react('plot',Object.entries(charts[i][1]).map(([k,pts])=>({type:'scatter',mode:'lines',name:names[k],
x:pts.map(p=>p&&p[0]),y:pts.map(p=>p&&p[1]),line:{color:{GPS:'#145ca4',baseline:'#c55e15',ecc:'#148266'}[k]}})),
{xaxis:{title:'Восток, м'},yaxis:{title:'Север, м',scaleanchor:'x'},legend:{orientation:'h'},margin:{t:15},uirevision:i},
{responsive:true,scrollZoom:true,displaylogo:false});}menu.onchange=draw;draw();</script></html>'''
    (OUT/'comparison.html').write_text(page.replace('CHARTS',json.dumps(charts)).replace('METRICS',json.dumps(results)))


if __name__=='__main__':
    main()
