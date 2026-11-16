#!/usr/bin/env python3
"""@file full_flight_study.py
@brief Полные прогоны записи на плате с показаниями контроллера и без них; сохранить результаты для оценки дрейфа.
Запуск: tools/webui/.venv/bin/python tools/full_flight_study.py (веб-сервер :8080 и USB-плата).
GPS в расчёт VO не передаётся; сравнение выполняется отдельно.
"""
import json
from pathlib import Path
import time
import urllib.request

BASE = 'http://localhost:8080'  ##< Адрес веб-интерфейса.
ROOT = Path(__file__).resolve().parents[1]  ##< Корень проекта.
OUT = ROOT/'desktop/logs/full_flight_20261116'  ##< Постоянные результаты вне удаляемого кэша.


def get(path):
    """@brief Получить JSON API. @param path маршрут @return ответ."""
    with urllib.request.urlopen(BASE+path,timeout=90) as response:
        return json.load(response)


def main():
    """@brief Выполнить два полных прогона и сохранить результаты; не изменять обработку между ними."""
    OUT.mkdir(parents=True,exist_ok=True)
    sources = get('/api/research/sources')
    source = next(s for s in sources['sources'] if s['name']=='007_0101_1202')
    for name,imu in [('phase_imu',True),('phase_no_imu',False)]:
        if (OUT/(name+'.json')).is_file():
            print('Already complete:',name,flush=True)
            continue
        options = dict(name=source['name'],where='board',mode='height',height=10,masked=False,
                       start_sec=0,end_sec=source['duration'],phase_w=64,response=.2,
                       roll=imu,pitch=imu,yaw=imu,heading=False,still=imu,
                       log=sources['logs'][0] if imu else '',metrics_only=True)
        request = urllib.request.Request(BASE+'/api/research/run',data=json.dumps(options).encode(),
                                         headers={'Content-Type':'application/json'})
        with urllib.request.urlopen(request,timeout=90) as response:
            start = json.load(response)
        if not start.get('ok'):
            raise RuntimeError(start)
        (OUT/(name+'_request.json')).write_text(json.dumps({'id':start['id'],'options':options},indent=2))
        print('START',name,start['id'],source['frames'],'frames',flush=True)
        deadline = time.monotonic()+7500
        last_msg = ''
        while time.monotonic()<deadline:
            state = get('/api/research/state')
            if state['id']!=start['id']:
                raise RuntimeError('Прогон заменён другим запуском')
            if state['msg']!=last_msg:
                print(name,state['msg'],flush=True)
                last_msg = state['msg']
            if not state['running']:
                if state.get('error') or 'result' not in state:
                    raise RuntimeError(state)
                result = state['result']
                if len(result['frames'])!=source['frames']:
                    raise RuntimeError('Прогон содержит не все кадры видео')
                (OUT/(name+'.json')).write_text(json.dumps(result,ensure_ascii=False))
                with urllib.request.urlopen(BASE+'/researchfile/'+start['id']+'/result.csv',timeout=60) as response:
                    (OUT/(name+'.csv')).write_bytes(response.read())
                print('DONE',name,result['summary'],flush=True)
                break
            time.sleep(2)
        else:
            raise RuntimeError('Превышено время ожидания')


if __name__=='__main__':
    main()
