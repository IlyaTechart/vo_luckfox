"""Сравнивает визуальные шаги и трёхмерные GPS-фиксации на общих часах экспозиций."""
import bisect
import csv
import json
import math
from pathlib import Path

here = Path(__file__).resolve().parent
flight = next((here.parent/'flights').glob('*__008_0101_1203'))
def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))
def interp(t, times, values):
    # На границе используем две ближайшие точки внутри участка, без чтения соседней траектории.
    i = max(1,min(len(times)-1,bisect.bisect_left(times,t)))
    w = (t-times[i-1])/(times[i]-times[i-1])
    return values[i-1] + w*(values[i]-values[i-1])
def cumulative(values):
    length=[0.]
    for a,b in zip(values,values[1:]):
        length.append(length[-1]+abs(b-a))
    return length

import sys
steps=rows(here/('steps_'+(sys.argv[1] if len(sys.argv)>1 else '1')+'.csv'))
t=[float(s['t']) for s in steps]
video=[int(s['index'])/30 for s in steps]
assert len(t)==1921 and video[0]==35 and video[-1]==99 and all(a<b for a,b in zip(t,t[1:]))
with (here/'.build/heights.csv').open() as stream:
    heights=[float(r[1]) for r in csv.reader(stream)]
laser=[r for r in rows(flight/'range.csv') if r['kind']=='RX' and r['result'] in ('ok','no_value') and t[0]<=int(r['mono_ns'])*1e-9<=t[-1]]
lt=[int(r['mono_ns'])*1e-9 for r in laser]
def trajectories():
    result={k:[0j] for k in ('laser','fc','blend','laser_hold','fc_hold','blend_hold')}
    velocities={k:0j for k in result}
    last=0
    last_ok=None
    for i,s in enumerate(steps[1:],1):
        if s['mode']=='DROP':
            for path in result.values():path.append(path[-1])
            continue
        dt=t[i]-t[last]
        h=(heights[last]+heights[i])/2
        j=bisect.bisect_right(lt,t[i])-1
        hl=h
        if j>=0 and t[i]-lt[j]<0.5 and laser[j]['result']=='ok':
            hl=int(laser[j]['mm'])*.001*float(s['cos_tilt'])
        delta=complex(float(s['de_per_m']),float(s['dn_per_m']))
        scales={'fc':h,'laser':hl,'blend':(h+hl)/2}
        for k,path in result.items():
            step=delta*scales[k.split('_')[0]]
            if s['mode']=='OK':
                retain=math.exp(-dt/0.12) if last_ok is not None and t[i]-last_ok<0.35 else 0.
                velocities[k]=velocities[k]*retain+step/dt*(1-retain)
            elif k.endswith('_hold') and last_ok is not None and t[i]-last_ok<=0.35:
                step=velocities[k]*dt
            path.append(path[-1]+step)
        if s['mode']=='OK':last_ok=t[i]
        last=i
    return result
tracks=trajectories()
gps=[r for r in rows(flight/'gps_track.csv') if t[0]<=float(r['t'])<=t[-1] and int(r['fix'])>=3]
gt=[float(r['t']) for r in gps];assert all(a<b for a,b in zip(gt,gt[1:]))
lat0=float(gps[0]['lat']);lon0=float(gps[0]['lon']);radius=6378137
coords=[radius*complex(math.radians(float(r['lon'])-lon0)*math.cos(math.radians(lat0)),math.radians(float(r['lat'])-lat0)) for r in gps]
grid=sorted(set(t+gt)); G=[interp(v,gt,coords)-interp(t[0],gt,coords) for v in grid]
players=[interp(v,t,video) for v in grid]
def metrics(g,v,ts):
    e=[a-b for a,b in zip(v,g)]
    square=sum((b-a)*(abs(x)**2+(x.conjugate()*y).real+abs(y)**2)/3 for a,b,x,y in zip(ts,ts[1:],e,e[1:]))
    return dict(gps_m=cumulative(g)[-1],vo_m=cumulative(v)[-1],rmse_m=math.sqrt(square/(ts[-1]-ts[0])),finish_m=abs(e[-1]),max_m=max(map(abs,e)))
curves={k:[interp(v,t,path) for v in grid] for k,path in tracks.items()}
m={k:metrics(G,v,grid) for k,v in curves.items()}
print(json.dumps(m,indent=2))
from collections import Counter
print('clock',t[-1]-t[0],'modes',Counter(s['mode'] for s in steps),'gps edges',gt[0]-t[0],t[-1]-gt[-1])

# Вес высоты ФК калибруется только по длине первой половины 0:35–1:07.
# Траектории в обеих половинах непрерывны и начинаются в 0:35.
cut=1920//2
z=grid.index(t[cut])
gps_first=cumulative(G[:z+1])[-1]
laser_first=cumulative(tracks['laser'][:cut+1])[-1]
fc_first=cumulative(tracks['fc'][:cut+1])[-1]
weight=min(1,max(0,(gps_first-laser_first)/(fc_first-laser_first)))
curves['calibrated']=[a+(b-a)*weight for a,b in zip(curves['laser'],curves['fc'])]
m['calibrated']=metrics(G,curves['calibrated'],grid)
tail={k:metrics(G[z:],v[z:],grid[z:]) for k,v in curves.items()}
print('weight',weight,'calibrated',m['calibrated'],'second half',tail['calibrated'])
timing=[float(s['work_ms']) for s in steps if s['mode']!='DROP']
latency=sorted(float(s['latency_ms']) for s in steps if s['mode']!='DROP')
out=dict(flight=flight.name,interval=[35,99],seconds=t[-1]-t[0],frames=len(steps),modes=dict(Counter(s['mode'] for s in steps)),mean_work_ms=sum(timing)/len(timing),p95_latency_ms=latency[int(.95*(len(latency)-1))],max_latency_ms=max(latency),weight_from_first_half=weight,metrics=m,second_half=tail)
tag=sys.argv[1] if len(sys.argv)>1 else '1'
(here/f'metrics_{tag}.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
if tag=='1':
    names=['GPS','Равные веса датчиков','Вес из первой половины']
    paths=[G,curves['blend'],curves['calibrated']]
    with (here/'tracks.csv').open('w') as stream:
        writer=csv.writer(stream)
        writer.writerow(['video_s','capture_s','gps_e_m','gps_n_m','equal_e_m','equal_n_m','cal_e_m','cal_n_m','gps_path_m','equal_path_m','cal_path_m'])
        lengths=[cumulative(path) for path in paths]
        for i in range(len(grid)):
            writer.writerow([round(x,6) for x in [players[i],grid[i],*[v for path in paths for v in (path[i].real,path[i].imag)],*[l[i] for l in lengths]]])
    js=(here.parent/'vo/tools/vendor/plotly-2.35.2.min.js').read_text()
    html='<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>008 · 0:35–1:39</title><style>body{max-width:1200px;margin:2rem auto;font:16px system-ui;color:#203447;padding:0 1rem}#map{height:62vh}#err,#length{height:32vh}</style><h1>Полёт 008 · видео 0:35–1:39</h1><p>Общий старт в (0, 0). Курс задаёт полётный контроллер. Для третьей линии вес датчиков определён по длине GPS-пути до 1:07.</p><div id="map"></div><div id="length"></div><div id="err"></div><script>'+js+'</script><script>'
    for div,xlabel,ylabel in [('map','Восток, м','Север, м'),('length','Время видео, с','Пройденный путь, м'),('err','Время видео, с','Расхождение с GPS, м')]:
        data=[]
        for i,(name,path) in enumerate(zip(names,paths)):
            if div=='err' and i==0:continue
            x=[a.real for a in path] if div=='map' else players
            y=[a.imag for a in path] if div=='map' else lengths[i] if div=='length' else [abs(a-b) for a,b in zip(G,path)]
            data.append(dict(name=name,x=x,y=y,mode='lines',customdata=players,hovertemplate='Видео %{customdata:.2f} с<br>%{x:.2f}, %{y:.2f}'))
        layout=dict(xaxis=dict(title=xlabel),yaxis=dict(title=ylabel),margin=dict(t=25))
        if div=='map':layout['yaxis']['scaleanchor']='x'
        html+=f'Plotly.newPlot("{div}",{json.dumps(data)},{json.dumps(layout)},{{responsive:true,scrollZoom:true}});'
    (here/'comparison.html').write_text(html+'</script></html>')
