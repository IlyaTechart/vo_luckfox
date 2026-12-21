"""@file scale.py
@brief Сверить относительное расширение с JC02 после завершения VO. Запуск python research/scale.py.
"""
import csv
import json
import numpy as np
from report import FLIGHTS, HERE, LOG, reference


def sample(key):
    """@brief Сравнить коэффициент масштаба и относительную скорость изменения высоты.
    @param key Запись. @return Измерения, удовлетворяющие условиям на время и источник.
    """
    folder=LOG/f's4_{key}'
    begin,end=json.loads((folder/'stats.json').read_text())['FULL']['span_video_s']
    info,board=reference(key)
    with (folder/'metric.csv').open() as stream:
        rows=list(csv.DictReader(stream))
    by_id={int(row['frame']):i for i,row in enumerate(rows)}
    t=np.array([float(row['t']) for row in rows])
    h=np.array([float(row['h']) if row['src']=='jc02' and row['reason']=='laser_confirmed'
                else np.nan for row in rows])
    video=np.interp(t-info['origin_t'],board['t'],board['video'])
    for line in (folder/'err').read_text().splitlines():
        cols=line.split()
        if cols[0]!='FIVE' or cols[8]!='1':
            continue
        i=by_id[int(cols[1])]
        if i<1 or not begin<=video[i]<=end or not 0<t[i]-t[i-1]<=.06:
            continue
        # Высота скачет из-за рельефа и наклона. Берём локальный наклон за 0,4 с.
        a,b=np.searchsorted(t,t[i]+np.array([-.2,.2]))
        if b-a<8 or not np.all(np.isfinite(h[a:b])) or np.min(h[a:b])<2:
            continue
        dt=t[a:b]-np.mean(t[a:b])
        slope=dt.dot(h[a:b])/dt.dot(dt)
        predicted=-slope*(t[i]-t[i-1])/h[i]
        yield (float(cols[10]),predicted)


def describe(key,x):
    """@brief Сравнить ошибки масштаба и знаки при заметном перепаде.
    @param key Имя группы. @param x Пары оптического и лазерного масштаба. @return Сводка.
    """
    a,b=x.T
    active=abs(b)>=.001
    return dict(flight=key,n=len(a),median_abs_ppm=round(np.median(abs(a-b))*1e6,1),
                zero_abs_ppm=round(np.median(abs(b))*1e6,1),
                active=int(active.sum()),same_sign=int((a[active]*b[active]>0).sum()),
                closer_than_zero=int((abs(a-b)<abs(b)).sum()))


if __name__=='__main__':
    groups={key:np.array(list(sample(key))) for key in FLIGHTS}
    groups['all']=np.vstack(list(groups.values()))
    result=[describe(key,val) for key,val in groups.items()]
    with (HERE/'scale.csv').open('w',newline='') as out:
        writer=csv.DictWriter(out,fieldnames=result[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(result)
