"""Офлайн-сравнение VO и GPS на двух сохранённых частях полёта 008."""
import csv
import math
from bisect import bisect_left, bisect_right
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
FLIGHT = next((HERE.parent / 'flights').glob('*__008_0101_1203'))
CLIPS = [(1050, 2970), (4500, 9630)]

def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))

def interp(t, times, values):
    i = min(max(1, bisect_left(times, t)), len(times) - 1)
    frac = (t - times[i-1]) / (times[i] - times[i-1])
    return values[i-1] + frac * (values[i] - values[i-1])

def make_inputs(first, last):
    steps = rows(HERE / f'steps_{first}.csv')
    assert [int(r['index']) for r in steps] == list(range(first, last+1))
    assert steps[0]['mode'] == 'INIT'
    times = [float(s['t']) for s in steps]
    with (HERE / '.build/heights.csv').open() as stream:
        heights = [float(r[1]) for r in csv.reader(stream)][first-1050:last-1049]
    laser = [(int(r['mono_ns'])*1e-9, float(r['mm'])*.001 if r['result']=='ok' else None)
             for r in rows(FLIGHT/'range.csv') if r['kind']=='RX' and r['result'] in ('ok','no_value')
             and times[0] <= int(r['mono_ns'])*1e-9 <= times[-1]]
    lt = [t for t,_ in laser]
    samples = []
    prev = 0
    for i,s in enumerate(steps[1:],1):
        dt = times[i]-times[prev]
        h_fc = (heights[prev]+heights[i])/2
        j = bisect_right(lt,times[i])-1
        h_laser = h_fc
        if j>=0 and times[i]-lt[j]<.5 and laser[j][1] is not None:
            h_laser=laser[j][1]*float(s['cos_tilt'])
        samples.append((times[i],dt,s['mode'],complex(float(s['de_per_m']),float(s['dn_per_m'])),h_fc,h_laser))
        if s['mode']!='DROP':
            prev=i
    return times,samples

def integrate(samples, fc_weight, hold, smooth=False, window=1):
    path=[0j]
    velocity=0j
    last_ok=-math.inf
    history=[]
    for t,dt,mode,step,h_fc,h_laser in samples:
        delta=0j
        if mode=='OK':
            delta=step*(h_fc*fc_weight+h_laser*(1-fc_weight))
            retain=math.exp(-dt/.12) if t-last_ok<.35 else 0
            if t-last_ok>=.35:
                history.clear()
            history.append(delta/dt)
            history=history[-window:]
            observed=(complex(median(v.real for v in history),median(v.imag for v in history))
                      if window>1 else history[-1])
            velocity=velocity*retain+(1-retain)*observed
            last_ok=t
        elif mode=='LOST' and smooth and hold>0 and math.isfinite(last_ok):
            # Скорость линейно снижается до нуля. Учитываем только покрытую часть шага.
            a=min(hold,max(0,t-dt-last_ok))
            b=min(hold,max(a,t-last_ok))
            delta=velocity*(b-a)*(1-(a+b)/(2*hold))
        elif mode=='LOST' and t-last_ok<=hold:
            delta=velocity*dt
        path.append(path[-1]+delta)
    return path

def ground_truth(times,first):
    gps=[r for r in rows(FLIGHT/'gps_track.csv') if int(r['fix'])>=3 and times[0]<=float(r['t'])<=times[-1]]
    gt=[float(r['t']) for r in gps]
    lat0=float(gps[0]['lat'])
    lon0=float(gps[0]['lon'])
    points=[6378137*complex(math.radians(float(r['lon'])-lon0)*math.cos(math.radians(lat0)),math.radians(float(r['lat'])-lat0)) for r in gps]
    grid=sorted(set(times+gt))
    g0=interp(grid[0],gt,points)
    g=[interp(t,gt,points)-g0 for t in grid]
    video=[interp(t,times,range(first,first+len(times)))/30 for t in grid]
    return grid,g,video

def cumulative(points):
    result=[0.]
    for a,b in zip(points,points[1:]):
        result.append(result[-1]+abs(b-a))
    return result

def compare(inputs, references, weight, hold, smooth=False, window=1):
    out=[]
    v0=g0=0j
    total_area=duration=gp=vp=0.
    for (times,samples),(grid,g,video) in zip(inputs,references):
        local=integrate(samples,weight,hold,smooth,window)
        v=[v0+interp(t,times,local) for t in grid]
        g=[g0+p for p in g]
        err=[b-a for a,b in zip(g,v)]
        area=sum((t1-t0)*(abs(a)**2+(a.conjugate()*b).real+abs(b)**2)/3 for t0,t1,a,b in zip(grid,grid[1:],err,err[1:]))
        total_area+=area
        duration+=grid[-1]-grid[0]
        gl=cumulative(g)
        vl=cumulative(v)
        for t,vt,gg,vv,lg,lv,e in zip(grid,video,g,v,gl,vl,err):
            out.append((vt,t,gg.real,gg.imag,vv.real,vv.imag,gp+lg,vp+lv,abs(e)))
        gp+=gl[-1]
        vp+=vl[-1]
        g0,v0=g[-1],v[-1]
    assert out[0][2:6]==(0.,)*4
    i=max(range(len(out)),key=lambda i:out[i][-1])
    return dict(gps_m=gp,vo_m=vp,diff_pct=100*(vp/gp-1),rmse_m=math.sqrt(total_area/duration),end_m=abs(v0-g0),max_m=out[i][-1],max_video_s=out[i][0]),out

if __name__=='__main__':
    from report import save
    inputs=[make_inputs(*clip) for clip in CLIPS]
    references=[ground_truth(t,first) for (t,_),(first,_) in zip(inputs,CLIPS)]
    save(inputs,references,compare,HERE)
