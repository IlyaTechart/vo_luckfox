"""GPS-оценка парного опыта. Запуск интерпретатором tools/webui/.venv/bin/python."""
import csv
import json
from pathlib import Path
import sys
import numpy as np

root = Path(__file__).resolve().parents[2]
out = root/'experiments/results'
flight = root/'video/flights/001_0101_1203'
sys.path.insert(0,str(root/'tools'))
from track_compare import fit_rot
from webui.flight_gps import board_gps_points

def read(path):
    with path.open() as stream:
        return list(csv.DictReader(row for row in stream if not row.startswith('#')))

def col(rows, name):
    return np.array([float(r[name]) for r in rows])

def project(times, source_t, xy):
    return np.column_stack([np.interp(times,source_t,v) for v in xy.T])

def rotate(xy, angle, mirror=1):
    c,s=np.cos(angle),np.sin(angle)
    return xy @ np.array([[c,s],[-s*mirror,c*mirror]])

gt,lat,lon,_=np.array(list(board_gps_points(flight/'gps_track.csv'))).T
track=read(flight/'track.csv')
bt=col(track,'t')
bt_valid=(bt>=gt[0]) & (bt<=gt[-1])
lat0=np.interp(bt[bt_valid][0],gt,lat)
gps=np.column_stack((np.deg2rad(lon-lon[0])*np.cos(np.deg2rad(lat0)),np.deg2rad(lat-lat[0])))*6378137
board=np.column_stack([col(track,'x_m'),col(track,'y_m')])[bt_valid]
board-=board[0].copy()
# Единое преобразование бортовой системы осей из полного отчёта; масштаб строго 1.
gr=project(bt[bt_valid],gt,gps)-project([max(gt[0],bt[0])],gt,gps)
angle,_,mirror=fit_rot(*board.T,*gr.T,False)
base=read(out/'baseline.csv')
polar=read(out/'polar.csv')
t=col(base,'t')
assert np.array_equal(t,col(polar,'t')) and np.array_equal(col(base,'frame'),col(polar,'frame'))
assert np.all(np.diff(t)>0) and gt[0]<=t[0]<t[-1]<=gt[-1]
first=next(r for r in read(flight/'frames.csv') if r['frame']==base[0]['frame'])
psi0=np.deg2rad(float(first['psi_deg']))
grid=np.union1d(t,gt[(gt>t[0]) & (gt<t[-1])])
G=project(grid,gt,gps)
G-=G[0].copy()
player=np.interp(grid,t,np.arange(len(t))/30+420)
dt=np.diff(grid)
# GPS-путь по принятому отчётом сглаживанию ±1 с и прореживанию до шага >=1 с.
lo=np.searchsorted(gt,gt-1); hi=np.searchsorted(gt,gt+1)
summed=np.vstack([np.zeros(2),np.cumsum(gps,axis=0)])
smooth=(summed[hi]-summed[lo])/(hi-lo)[:,None]
ids=[]
for i in np.flatnonzero((gt>=bt[0]) & (gt<=bt[-1])):
    if not ids or gt[i]-gt[ids[-1]]>=1:
        ids.append(i)
length=np.r_[0,np.cumsum(np.linalg.norm(np.diff(smooth[ids],axis=0),axis=1))]
gps_path=np.diff(np.interp(t[[0,-1]],gt[ids],length))[0]
stats={'gps_m':gps_path,'board_rotation':np.rad2deg(angle),'initial_psi':np.rad2deg(psi0),'mirror':mirror}
paths=[G]
errors=[]
for name,rows in [('baseline',base),('polar',polar)]:
    xy=np.column_stack((col(rows,'x_m'),col(rows,'y_m')))
    trajectory=rotate(rotate(xy,-psi0),angle,mirror)
    v=project(grid,t,trajectory)
    paths.append(v)
    diff=v-G
    norm=np.linalg.norm(diff,axis=1)
    errors.append(norm)
    # Точный интеграл квадрата линейно интерполированной ошибки по общим часам.
    a,b=diff[:-1],diff[1:]
    metrics={'length_m':np.linalg.norm(np.diff(xy,axis=0),axis=1).sum(),
        'rmse_m':np.sqrt(np.sum(dt*np.sum(a*a+a*b+b*b,axis=1)/3)/np.sum(dt)),
        'end_m':norm[-1],'max_m':max(norm),'max_video_s':player[norm.argmax()],
        'ok':sum(r['mode']=='OK' for r in rows),'lost':sum(r['mode']=='LOST' for r in rows),
        'init':sum(r['mode']=='INIT' for r in rows),'ms_median':np.median(col(rows,'ms')),
        'ms_p95':np.percentile(col(rows,'ms'),95),'phase':sum(r['algorithm']=='phase' for r in rows)}
    segment=(player>=582.2)&(player<=612.2)
    metrics['turn_rmse_m']=np.sqrt(np.trapezoid(norm[segment]**2,grid[segment])/np.ptp(grid[segment]))
    metrics['at_9m57s2_m']=np.interp(597.2,player,norm)
    stats[name]=metrics
offset=col(polar,'yaw_deg')-col(base,'yaw_deg')
stats.update(corrections=int(np.sum(np.abs(np.diff(offset))>.001)),final_offset_deg=offset[-1],
             max_abs_offset_deg=max(abs(offset)),frames=len(t),last_video_s=player[-1])
(out/'metrics.json').write_text(json.dumps(stats,indent=2,default=float)+'\n')

# Обе траектории целиком; подсказка использует время плеера.
colors=['#242b35','#1872ba','#c45b09']
names=['GPS','Текущий VO','Полярный VO']
def trace(x,y,label,color,tip):
    return dict(type='scatter',mode='lines',x=x.round(4).tolist(),y=y.round(4).tolist(),name=label,
                line=dict(color=color,width=2),customdata=player.round(2).tolist(),hovertemplate=tip)
p=[trace(*v.T,label,c,'Восток %{x:.1f} м · Север %{y:.1f} м<br>Видео %{customdata:.1f} с') for v,label,c in zip(paths,names,colors)]
e=[trace(player,v,label,c,'Видео %{x:.1f} с · ошибка %{y:.2f} м') for v,label,c in zip(errors,names[1:],colors[1:])]
html='''<!doctype html><html lang="ru"><meta charset="utf-8"><title>GPS и две версии VO</title>
<style>body{max-width:1200px;margin:2rem auto;font:16px system-ui;color:#243445}#map{height:65vh}#err{height:32vh}</style>
<h1>001_0101_1203 · с 7:00 до 10:47,2</h1><p>Общий старт и масштаб высоты 1:1. Щелчок по легенде скрывает линию.</p>
<div id="map"></div><div id="err"></div><script>INLINE_PLOTLY</script><script>'''
html=html.replace('INLINE_PLOTLY',(root/'tools/vendor/plotly-2.35.2.min.js').read_text())
for div,data,title,x,y in [('map',p,'Траектория','Восток, м','Север, м'),('err',e,'Расстояние до GPS','Время видео, с','Ошибка, м')]:
    layout=dict(title=title,xaxis=dict(title=x),yaxis=dict(title=y),margin=dict(t=45,b=55))
    if div=='map':
        layout['yaxis']['scaleanchor']='x'
    html+=f'Plotly.newPlot("{div}",{json.dumps(data)},{json.dumps(layout)},{{responsive:true,scrollZoom:true}});\n'
(out/'comparison.html').write_text(html+'</script></html>')
print(json.dumps(stats,indent=2,default=float))
