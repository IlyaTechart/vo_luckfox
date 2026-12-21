"""@file report.py
@brief Сводка по готовым повторам без пересчёта VO. Запуск python research/report.py.
"""
import csv
import json
from pathlib import Path
from statistics import mean
import numpy as np
from run import DATA, LOG, ROOT, judge

HERE = Path(__file__).resolve().parent  # Результаты внутри песочницы.
FLIGHTS = ('022','023','04','10','16')  # В порядке записи.
LABEL = ('Контроль','Яркость','Перенос','Поворот','Масштаб','Вес от грубой ФК',
         'Масштаб без проверки яркости','Вес от центра','Окна при отказе центра',
         'Масштаб, минимум 4 окна','Вес от центра, минимум 4 окна',
         'Проверка результата 4','Выбор модели по полоскам','Проверка расширения',
         'Расширение по JC02','JC02 и контроль по полоскам','Проверка расширения по JC02',
         'Отсев по NCC','Выбор модели с весом по пику','Выбор модели с весом по NCC','Этапы 1–4 с весом по пику',
         'Выбор модели с весом по области 3×3','Этапы 1–4 с весом по области 3×3')


def reference(key):
    """@brief Загрузить эталон только для анализа завершённых прогонов.
    @param key Код полёта. @return Шкала кадров и координаты GPS.
    """
    name = json.loads((DATA/'runs'/('pc17_deploy_'+key)/'summary.json').read_text())['flight']
    flight = ROOT.parents[1] / 'video/flights' / name
    info = json.loads((DATA/'_cache'/name/'timeline.json').read_text())
    if name in {x.name for x in judge.CAPTURE_CLOCK_FLIGHTS}:
        info,_ = judge.december4_schedule(flight,info)
        board = judge.december4_reference(flight,info)
    else:
        data = (flight/'track_compare.html').read_text().split('const D = ',1)[1]
        board = json.JSONDecoder().raw_decode(data)[0]
    return info,board


def components(ref, data, segment):
    """@brief Проекции ошибки финиша на последнюю хорду GPS длиной от 5 метров.
    @param ref Эталон полёта. @param data Массив t,x,y. @param segment Оценка судьи.
    @return Продольная и поперечная компоненты в метрах, положительное направление влево.
    """
    info,b = ref
    t,x,y = data
    clock = np.array(b['t'])
    video = np.array(b['video'])
    a,z = segment['span_video_s']
    grid = np.r_[a,video[(video>a)&(video<z)],z]
    gps_time = np.interp(b['gt'],clock,video)
    gps = np.interp(grid,gps_time,np.array(b['gx'])+1j*np.array(b['gy']))
    vo = np.interp(np.interp(grid,video,clock), t-info['origin_t'], x+1j*y)
    gps -= gps[0]
    vo -= vo[0]
    i = np.flatnonzero((grid>=a+1)&(abs(gps)>=5)&(abs(vo)>=5))[0]
    error = vo[-1]*np.exp(1j*np.angle(gps[i]/vo[i]))-gps[-1]
    if abs(abs(error)-segment['end_err_m'])>.00501:
        raise ValueError('Ошибка не совпала с оценкой судьи')
    tail = gps[-1]-gps
    direction = tail[np.flatnonzero(abs(tail)>=5)[-1]]
    rotated = error*np.conj(direction)/abs(direction)
    return round(rotated.real,3),round(rotated.imag,3)


def report():
    """@brief Собрать таблицы для просмотра и анализа. @return Нет."""
    refs = {k:reference(k) for k in FLIGHTS}
    out = ['# Проверка ФК на ПК', '',
           'В каждой ячейке RMSE и ошибка финиша по FULL, м. Максимум учитывает обе метрики на S1–S6. Средние по пяти полётам имеют равный вес.', '',
           '|Этап|03.12 · 022|03.12 · 023|04.12|10.12|16.12|Средние, м|Зачёт|Максимум|',
           '|---|---|---|---|---|---|---|---|---|']
    details = []
    for stage,label in enumerate(LABEL):
        # Архивные варианты доступны в отдельном коммите исследования.
        if stage>=17 and not all((LOG/f's{stage}_{k}/stats.json').is_file() for k in FLIGHTS):
            continue
        cells,segments,full = [],[],[]
        for k in FLIGHTS:
            folder = LOG/f's{stage}_{k}'
            stats = json.loads((folder/'stats.json').read_text())
            data = np.loadtxt(folder/'metric.csv',delimiter=',',skiprows=1,usecols=(1,2,3)).T
            ref = stats['FULL']
            full.append(ref)
            cells.append(f"{ref['rmse_m']:.2f} / {ref['end_err_m']:.2f}")
            for part,r in stats.items():
                along,cross=components(refs[k], data, r)
                if part!='FULL':
                    segments.append(r)
                details.append(dict(stage=stage,flight=k,part=part,along_m=along,cross_m=cross,**r))
        worst = max(max(r['rmse_pct'],r['end_err_pct']) for r in segments)
        passed = sum(r['pass_3pct'] for r in segments)
        avg = ' / '.join(f'{mean(f[z] for f in full):.3f}' for z in ['rmse_m','end_err_m'])
        out.append('|'+ '|'.join([f'{stage}. {label}',*cells,avg,f'{passed}/30',f'{worst:.2f}%'])+'|')
    out.extend(['','[Таблица FULL и S1–S6](segments.csv) содержит курс привязки, ошибку длины и две проекции финиша на последнюю хорду GPS от 5 м. Поперечная компонента положительна влево. Время ПК исключает декодирование и подготовку вырезок. Сравнение по GPS выполнено после завершения VO.',''])
    (HERE/'RESULTS.md').write_text('\n'.join(out))
    with (HERE/'segments.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=details[0].keys(),lineterminator='\n')
        writer.writeheader()
        writer.writerows(details)


if __name__=='__main__':
    report()
