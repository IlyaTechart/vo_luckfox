"""Считает RMSE по времени и длину обеих траекторий на общих достоверных интервалах GPS."""
import csv
import json
import math
import cmath
from bisect import bisect_right
from pathlib import Path
import sys

here=Path(__file__).resolve().parent
sys.dont_write_bytecode=True
sys.path.insert(0,str(here.parent/'flight008_cut'))
from evaluate import integrate, interp

def raw(path,sep=','):
    with path.open() as f: return list(csv.reader(f,delimiter=sep))
def named(path):
    with path.open() as f: return list(csv.DictReader(f))
def score(out):
    info=json.loads((out/'input.json').read_text())
    poses=raw(out/'poses.csv')
    ids=[int(r[0]) for r in poses]
    t=[float(r[1]) for r in poses]
    steps=named(out/'steps.csv')
    assert [int(r['index']) for r in steps]==ids and all(a<b for a,b in zip(t,t[1:]))
    h=[float(r[1]) for r in raw(out/'heights.csv')]
    laser=raw(out/'laser.txt',' ')
    lt=[float(r[0]) for r in laser]
    samples=[]
    prev=0
    for i,s in enumerate(steps[1:],1):
        mode=s['mode']
        fc=(h[i]+h[prev])/2
        j=bisect_right(lt,t[i])-1
        hl=fc
        if j>=0 and t[i]-lt[j]<.5 and float(laser[j][1])>0:
            hl=float(laser[j][1])*.001*float(s['cos_tilt'])
        samples.append((t[i],t[i]-t[prev],mode,complex(float(s['de_per_m']),float(s['dn_per_m'])),fc,hl))
        if mode!='DROP': prev=i
    v=integrate(samples,.3,4,True,5)
    base=named(out/'baseline.csv')
    b_ids=[int(r['id']) for r in base]
    assert b_ids==sorted(set(b_ids)) and set(b_ids)<=set(ids) and b_ids[0]==ids[0]
    # Штатная ось x направо, y вперёд при старте. Курс ФК отсчитан от севера по часовой.
    rotation=cmath.exp(-1j*math.radians(info['first_yaw']))
    bcoords={int(r['id']):complex(float(r['x']),float(r['y']))*rotation for r in base}
    b=[]; pos=0j
    for idx in ids:
        pos=bcoords.get(idx,pos)
        b.append(pos)
    g=raw(out/'gps.csv')
    gt=[float(r[0]) for r in g]
    assert all(a<b for a,b in zip(gt,gt[1:]))
    lat,lon=map(float,g[0][1:])
    coords=[6378137*complex(math.cos(math.radians(lat))*math.radians(float(r[2])-lon),math.radians(float(r[1])-lat)) for r in g]
    grid=sorted(set(t+[ti for ti in gt if t[0]<ti<t[-1]]))
    origin=interp(t[0],gt,coords)
    curves=[[interp(ti,gt,coords)-origin for ti in grid]]+[[interp(ti,t,vs) for ti in grid] for vs in (b,v)]
    assert all(abs(z[0])<1e-6 for z in curves)
    duration=0.; active=0.; lengths=[0.]*3; errors=[0.,0.]; moving_error=[0.,0.]
    for i in range(1,len(grid)):
        a,c=grid[i-1],grid[i]
        j=bisect_right(gt,(a+c)/2)
        if gt[j]-gt[j-1]>2:continue
        dt=c-a
        duration+=dt
        for k,curve in enumerate(curves): lengths[k]+=abs(curve[i]-curve[i-1])
        speed=abs(coords[j]-coords[j-1])/(gt[j]-gt[j-1])
        if speed>=1: active+=dt
        for k,curve in enumerate(curves[1:]):
            x=curve[i-1]-curves[0][i-1];y=curve[i]-curves[0][i]
            area=dt*(abs(x)**2+(x*y.conjugate()).real+abs(y)**2)/3
            errors[k]+=area
            if speed>=1: moving_error[k]+=area
    assert duration>0 and all(all(math.isfinite(z.real) and math.isfinite(z.imag) for z in v) for v in curves)
    stats=dict(name=out.name,first_video_s=ids[0]/30,last_video_s=ids[-1]/30,n=len(t),scored_s=duration,omitted_gps_s=t[-1]-t[0]-duration,laser=info['laser_ok'],legacy=info['legacy'],gps_m=lengths[0],current_m=lengths[1],experimental_m=lengths[2],current_rmse=math.sqrt(errors[0]/duration),experimental_rmse=math.sqrt(errors[1]/duration),current_end=abs(curves[0][-1]-curves[1][-1]),experimental_end=abs(curves[0][-1]-curves[2][-1]),moving_s=active,moving_rmse=[math.sqrt(e/active) if active else None for e in moving_error],current_dropped=len(ids)-len(b_ids),experiment_dropped=sum(s['mode']=='DROP' for s in steps))
    with (out/'tracks.csv').open('w') as f:
        wr=csv.writer(f);wr.writerow(['capture_s','video_s','gps_e','gps_n','current_e','current_n','experimental_e','experimental_n'])
        for i,ti in enumerate(grid): wr.writerow([round(ti,6),round(interp(ti,t,ids)/30,5)]+[round(v,5) for curve in curves for v in (curve[i].real,curve[i].imag)])
    return stats
if __name__=='__main__':
    out=[score(p.parent) for p in sorted(here.glob('runs/*/input.json'))]
    (here/'metrics.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    for r in out: print(r['name'],*[round(r[k],2) for k in ('current_rmse','experimental_rmse','gps_m','current_m','experimental_m','current_end','experimental_end')],r['moving_rmse'])
