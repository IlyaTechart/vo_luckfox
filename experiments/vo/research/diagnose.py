"""@file diagnose.py
@brief Разобрать влияние начального курса после завершения VO. Запуск python research/diagnose.py 4.
"""
import csv
import json
import sys
import numpy as np
from report import reference, FLIGHTS, LOG, HERE


def compare(key, stage):
    """@brief Сопоставить штатную оценку и диагностику при общем для версий начальном угле.
    @param key Полёт. @param stage Номер опыта. @return Строки для FULL и S1–S6.
    """
    info,board = reference(key)
    clock,video = np.array(board['t']),np.array(board['video'])
    tg = np.interp(board['gt'],clock,video)
    gps = np.array(board['gx'])+1j*np.array(board['gy'])
    root = LOG/f's{stage}_{key}'
    bounds = json.loads((root/'stats.json').read_text())
    tracks = []
    for code in (0,stage):
        time,x,y = np.loadtxt(LOG/f's{code}_{key}'/'metric.csv',delimiter=',',
                              skiprows=1,usecols=(1,2,3)).T
        tracks.append((time-info['origin_t'],x+1j*y))
    for part,judged in bounds.items():
        a,b = judged['span_video_s']
        grid = np.r_[a, video[(video>a)&(video<b)], b]
        points = np.interp(grid,tg,gps)
        points -= points[0]
        knots = np.union1d(grid, tg[(tg>a)&(tg<b)])
        target = np.interp(knots,tg,gps)-np.interp(a,tg,gps)
        path = np.abs(np.diff(target)).sum()
        output = dict(stage=stage,flight=key,part=part)
        for index,(t,z) in enumerate(tracks):
            v = np.interp(np.interp(grid,video,clock),t,z)
            v -= v[0]
            i = np.flatnonzero((grid>=a+1)&(abs(points)>=5)&(abs(v)>=5))[0]
            rotation = np.exp(1j*np.angle(points[i]/v[i]))
            if index==0:
                common=rotation
            for name,r in ([('original',rotation)] if index==0 else [('tested',rotation),('fixed',common)]):
                error = np.interp(knots,grid,v*r)-target
                left,right = error[:-1],error[1:]
                rms = np.sqrt(np.dot(np.diff(knots),abs(left)**2+abs(right)**2+
                                     (left.conj()*right).real)/(3*(b-a)))
                end = abs(error[-1])
                if name=='tested':
                    if abs(rms-judged['rmse_m'])>.00501 or abs(end-judged['end_err_m'])>.00501:
                        raise ValueError((key,part,rms,end,judged))
                    output['align_change_deg'] = round(np.angle(rotation/common,deg=True),5)
                output[name+'_rmse_m']=round(rms,5)
                output[name+'_end_m']=round(end,5)
                output[name+'_worst_pct']=round(100*max(rms,end)/path,5)
        yield output


if __name__=='__main__':
    results = [row for code in sys.argv[1:] for flight in FLIGHTS for row in compare(flight,int(code))]
    with (HERE/'alignment.csv').open('w',newline='') as out:
        writer = csv.DictWriter(out,fieldnames=results[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(results)
