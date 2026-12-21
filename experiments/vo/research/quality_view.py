"""@file quality_view.py
@brief Автономный HTML по CSV песочницы. Запуск python research/quality_view.py.
"""
import csv
import json
from report import FLIGHTS, HERE, LABEL


def load(name):
    """@brief Считать таблицу эксперимента. @param name Имя CSV. @return Список строк."""
    with (HERE/name).open() as stream:
        return list(csv.DictReader(stream))


def build():
    """@brief Собрать сравнение пяти записей, доступное без сервера. @return Нет."""
    rows=load('alignment.csv')
    data={}
    for n in (0,4,12,17,18,19,20,21,22):
        prefix='tested' if n else 'original'
        data[n]=[[float(r[prefix+'_'+s]) for s in ('rmse_m','end_m','worst_pct')]
                 for k in FLIGHTS for p in ['FULL','S1','S2','S3','S4','S5','S6']
                 for r in rows if int(r['stage'])==(n or 4) and r['flight']==k and r['part']==p]
        assert len(data[n])==35
    curves=[[float(r[k]) for k in ('shift','peak_ratio','energy_ratio','p95_px')]
            for r in load('peak.csv') if r['flight']=='all']
    text=(HERE/'quality_template.html').read_text()
    (HERE/'quality.html').write_text(text.replace('/*DATA*/',json.dumps([data,LABEL,curves],ensure_ascii=False)))


if __name__=='__main__':
    build()
