"""@file windows.py
@brief Проверка боковых окон на соседних пикселях. Запуск python research/windows.py [replay].
"""
import csv
import json
import os
import sys
import numpy as np
import run
from report import LOG, HERE, FLIGHTS, reference

AUDIT = LOG/'windows'  # Диагностика отдельно от исходного режима 12.


def replay():
    """@brief Повторить выбор моделей с дополнительным журналом окон. @return Нет."""
    AUDIT.mkdir(exist_ok=True)
    run.LOG=AUDIT
    os.environ['VO_WINDOW_LOG']='1'
    for key in FLIGHTS:
        f=AUDIT/(key+'.y5')
        if not f.exists():
            f.symlink_to(LOG/f.name)
        run.replay(12,key)


def read(key):
    """@brief Проверить воспроизводимость и отобрать окна в границах FULL.
    @param key Код полёта. @return Массив локальных показателей и независимой проверки.
    """
    base=LOG/f's12_{key}'
    audited=AUDIT/base.name
    with (base/'metric.csv').open() as a,(audited/'metric.csv').open() as b:
        times={}
        for x,y in zip(csv.DictReader(a),csv.DictReader(b),strict=True):
            if any(x[k]!=y[k] for k in x if k!='ms'):
                raise ValueError((key,x['frame']))
            times[int(x['frame'])]=float(x['t'])
    info,_=reference(key)
    start,stop=json.loads((base/'stats.json').read_text())['FULL']['span_video_s']
    rows=[]
    with (audited/'err').open() as log:
        for line in log:
            if not line.startswith('WINDOW '):
                continue
            _,frame,window,*values=line.split()
            if start<=times[int(frame)]-info['origin_t']<=stop:
                rows.append(list(map(float,values)))
    return np.array(rows)


def describe(key,rows):
    """@brief Разбить признаки по заранее заданным границам.
    @param key Код полёта. @param rows Измерения в границах FULL. @return Строки CSV.
    """
    peak,psr,delta,score,gain,external=rows.T
    groups={'all':np.ones(len(rows),bool),'peak<0.5':peak<.5,'peak>=0.5':peak>=.5,
            'psr<20':psr<20,'psr>=20':psr>=20,'delta>2':delta>2,'delta<=2':delta<=2,
            'ncc<0.9':score<.9,'ncc>=0.9':score>=.9,'missing':~np.isfinite(gain),
            'worse':gain<-.005,'neutral':abs(gain)<=.005,'better':gain>.005}
    for group,select in groups.items():
        active=external[select & np.isfinite(external)]
        yield dict(flight=key,group=group,total=int(select.sum()),valid=len(active),
                   worse=int((active<-.005).sum()),better=int((active>.005).sum()),
                   median=round(float(np.median(active)),6) if len(active) else '')


if __name__=='__main__':
    if sys.argv[1:]==['replay']:
        replay()
    data={k:read(k) for k in FLIGHTS}
    data['all']=np.vstack(list(data.values()))
    rows=[r for k,v in data.items() for r in describe(k,v)]
    with (HERE/'windows.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
