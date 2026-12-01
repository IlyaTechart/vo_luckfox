"""Сравнение непрерывного прогона 008 с GPS; одинаковые настройки с опытом 0:35–1:39."""
import csv
import json
import math
from bisect import bisect_left, bisect_right
from collections import Counter
from pathlib import Path

here = Path(__file__).resolve().parent
flight = next((here.parent/'flights').glob('*__008_0101_1203'))
previous = here.parent/'flight008_segment'

def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))

def interp(x, ts, ys):
    """Линейная интерполяция, на границе GPS — по двум ближайшим фиксациям внутри участка."""
    j=max(1,min(bisect_left(ts,x),len(ts)-1))
    return ys[j-1]+(ys[j]-ys[j-1])*((x-ts[j-1])/(ts[j]-ts[j-1]))

def length(points):
    out=[0.]
    for a,b in zip(points,points[1:]):
        out.append(out[-1]+abs(b-a))
    return out

steps=read(here/'steps.csv')
assert steps[:1921]==read(previous/'steps_1.csv')
assert [int(s['index']) for s in steps]==list(range(1050,9631))
t=[float(s['t']) for s in steps]
u=[int(s['index'])/30 for s in steps]
assert all(a<b for a,b in zip(t,t[1:]))
with (here/'.build/heights.csv').open() as stream:
    heights=[float(r[1]) for r in csv.reader(stream)]
assert len(heights)==len(steps) and all(map(math.isfinite,heights))
laser=[r for r in read(flight/'range.csv') if r['kind']=='RX' and r['result'] in ('ok','no_value') and t[0]<=int(r['mono_ns'])*1e-9<=t[-1]]
lt=[int(r['mono_ns'])*1e-9 for r in laser]
xy=[0j]
last=0
for i,s in enumerate(steps[1:],1):
    if s['mode']=='DROP':
        xy.append(xy[-1]);continue
    fc=(heights[last]+heights[i])/2
    j=bisect_right(lt,t[i])-1
    hl=fc
    if j>=0 and t[i]-lt[j]<.5 and laser[j]['result']=='ok':
        hl=int(laser[j]['mm'])*.001*float(s['cos_tilt'])
    xy.append(xy[-1]+(fc+hl)/2*complex(float(s['de_per_m']),float(s['dn_per_m'])))
    last=i

gps=[r for r in read(flight/'gps_track.csv') if t[0]<=float(r['t'])<=t[-1] and int(r['fix'])>=3]
gt=[float(r['t']) for r in gps]
assert all(a<b for a,b in zip(gt,gt[1:]))
lat0,lon0=[float(gps[0][k]) for k in ('lat','lon')]
gpsxy=[6378137*complex(math.radians(float(r['lon'])-lon0)*math.cos(math.radians(lat0)),math.radians(float(r['lat'])-lat0)) for r in gps]
grid=sorted(set(gt+t))
origin=interp(t[0],gt,gpsxy)
G=[interp(ti,gt,gpsxy)-origin for ti in grid]
V=[interp(ti,t,xy) for ti in grid]
player=[interp(ti,t,u) for ti in grid]
dist=[v-g for v,g in zip(V,G)]; err=list(map(abs,dist)); gp,vp=length(G),length(V)
assert G[0]==V[0]==0j
mse=sum((b-a)*(abs(x)**2+(x.conjugate()*y).real+abs(y)**2)/3 for a,b,x,y in zip(grid,grid[1:],dist,dist[1:]))/(grid[-1]-grid[0])
prev=read(previous/'tracks.csv')
for r in prev:
    sec=float(r['video_s'])
    v=interp(sec,player,V)
    assert abs(v-complex(float(r['equal_e_m']),float(r['equal_n_m'])))<.0002
imax=max(range(len(err)),key=err.__getitem__)
def stamp(s):return f'{int(s)//60}:{s%60:04.1f}'
stats=dict(gps_m=gp[-1],vo_m=vp[-1],difference_m=vp[-1]-gp[-1],difference_pct=100*(vp[-1]/gp[-1]-1),rmse_m=math.sqrt(mse),end_m=err[-1],max_m=err[imax],max_video_s=player[imax],end_gps_en=[G[-1].real,G[-1].imag],end_vo_en=[V[-1].real,V[-1].imag],video_duration_s=u[-1]-u[0],real_duration_s=t[-1]-t[0],frame_counts=dict(Counter(s['mode'] for s in steps)),gps_samples=len(gps),max_gps_gap_s=max(b-a for a,b in zip(gt,gt[1:])),boundary_gps_s=[gt[0]-t[0],t[-1]-gt[-1]])
stats['checkpoints']=[]
for stop in (35,99,150,210,260,321):
    n=bisect_left(player,stop)
    stats['checkpoints'].append(dict(video_s=stop,gps_m=gp[n],vo_m=vp[n],separation_m=err[n]))
(here/'metrics.json').write_text(json.dumps(stats,indent=2,allow_nan=False)+'\n')
print(json.dumps(stats,indent=2))
with (here/'tracks.csv').open('w') as stream:
    out=csv.writer(stream);out.writerow(['video_s','capture_s','gps_e_m','gps_n_m','vo_e_m','vo_n_m','gps_path_m','vo_path_m','separation_m'])
    for i,v in enumerate(player):
        out.writerow([round(x,6) for x in (v,grid[i],G[i].real,G[i].imag,V[i].real,V[i].imag,gp[i],vp[i],err[i])])

js=(here.parent/'vo/tools/vendor/plotly-2.35.2.min.js').read_text()
html='<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>008 · 0:35–5:21</title><style>body{max-width:1200px;margin:2rem auto;padding:0 1rem;font:16px system-ui;color:#203447}#map{height:62vh}#path,#err{height:34vh}</style><h1>Полёт 008 · видео 0:35–5:21</h1><p>Один старт, подсказка по визуальной скорости, веса высот 50/50. Курс от ФК. Очередь RV1106 моделируется на ПК.</p>'
html+=f'<p>GPS {gp[-1]:.2f} м · VO {vp[-1]:.2f} м · RMSE {math.sqrt(mse):.2f} м · на финише {err[-1]:.2f} м</p><div id="map"></div><div id="path"></div><div id="err"></div><script>'+js+'</script><script>'
times=list(map(stamp,player)); c=['#1677ab','#c45710']
for div,xlabel,ylabel in [('map','Восток, м','Север, м'),('path','Время видео, с','Пройденный путь, м'),('err','Время видео, с','Расхождение, м')]:
    traces=[]
    for i,(name,series) in enumerate([('GPS',G),('VO',V)]):
        if div=='err' and i==0:continue
        x=[z.real for z in series] if div=='map' else player
        y=[z.imag for z in series] if div=='map' else (vp if i else gp) if div=='path' else err
        traces.append(dict(name=name if div!='err' else 'Расхождение',x=x,y=y,mode='lines',line=dict(color=c[i]),customdata=times,hovertemplate='Видео %{customdata}<br>%{x:.2f}, %{y:.2f}'))
    layout=dict(xaxis=dict(title=xlabel),yaxis=dict(title=ylabel),margin=dict(t=25))
    if div=='map':layout['yaxis']['scaleanchor']='x'
    html+=f'Plotly.newPlot("{div}",{json.dumps(traces)},{json.dumps(layout)},{{responsive:true,scrollZoom:true}});'
(here/'comparison.html').write_text(html+'</script></html>')
