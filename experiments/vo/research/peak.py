"""@file peak.py
@brief Сравнение формы пика на одних и тех же текстурах. Запуск python research/peak.py [replay].
"""
import csv
import subprocess
import sys
import numpy as np
from report import FLIGHTS, LOG, HERE


def load(key):
    """@brief Прочитать или получить заново пары с заданным сдвигом.
    @param key Запись. @return По девять сдвигов на каждое окно и ось.
    """
    file=LOG/f'peak_{key}.csv'
    if sys.argv[1:]==['replay']:
        with file.open('wb') as stream:
            subprocess.run([HERE.parent/'desktop/build/peak_probe', LOG/(key+'.y5')],
                           stdout=stream,check=True)
    data=np.loadtxt(file,delimiter=',',skiprows=1).reshape(-1,9,8)
    if not np.all(data[:,:,3]==np.arange(8,17)/8) or np.any(np.diff(data[:,:,:3],axis=1)):
        raise ValueError('Порядок контрольных сдвигов нарушен')
    return data


def stats(key,rows):
    """@brief Считать медианы только для общих валидных текстур и осей.
    @param key Запись. @param rows Группы по девять сдвигов. @return Строки сводки.
    """
    good=rows[np.all(rows[:,:,6]==1,axis=1)]
    for i in range(9):
        selected=good[:,i,:]
        rel=selected[:,[4,7]]/good[:,0,[4,7]]
        yield dict(flight=key,shift=1+i/8,tests=len(rows),valid=int(rows[:,i,6].sum()),
                   paired=len(good),peak_ratio=round(np.median(rel[:,0]),5),
                   energy_ratio=round(np.median(rel[:,1]),5),
                   median_px=round(np.median(selected[:,5]),5),
                   p95_px=round(np.quantile(selected[:,5],.95),5))


if __name__=='__main__':
    data={k:load(k) for k in FLIGHTS}
    data['all']=np.concatenate(list(data.values()))
    rows=[r for k,v in data.items() for r in stats(k,v)]
    with (HERE/'peak.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0],lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
