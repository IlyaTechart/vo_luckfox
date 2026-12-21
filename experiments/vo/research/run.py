"""@file run.py
@brief Непрерывный повтор пяти полётов. Из experiments/vo выполнить python research/run.py 0 16.
"""
import csv
import json
import os
import subprocess
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]  # Корень изолированной копии.
LOG = ROOT / 'desktop/logs/five'  # Результаты и вырезки.
DATA = ROOT.parents[1] / 'desktop/logs/goal_3pct'  # Входы прежних проверок только для чтения.
sys.path.insert(0, str(ROOT / 'tools'))
import vo_benchmark as judge


def evaluate(flight, cache, reference, rows):
    """@brief Посчитать метрики после завершения VO.
    @param flight Каталог записи. @param cache Время экспозиций.
    @param reference Неизменные границы участков. @param rows Строки траектории.
    @return Метрики штатного судьи и компоненты финишной ошибки.
    """
    info = json.loads((cache / 'timeline.json').read_text())
    if flight.name in {x.name for x in judge.CAPTURE_CLOCK_FLIGHTS}:
        info, _ = judge.december4_schedule(flight, info)
        board = judge.december4_reference(flight, info)
    else:
        data = (flight / 'track_compare.html').read_text().split('const D = ', 1)[1]
        board = json.JSONDecoder().raw_decode(data)[0]
    t, x, y, dist, mode, ms = np.array([[float(row[k]) for k in
        ('t','x','y','dist','mode','ms')] for row in rows]).T
    t -= info['origin_t']
    z = ((x-x[0])+1j*(y-y[0])) * complex(info['rot_real'],info['rot_imag'])
    stats = {}
    for name, part in reference.items():
        a,b = part['span_video_s']
        stats[name] = judge.evaluate_segment(board,t,z,dist,mode,ms,a,b)
    return stats


def replay(stage, key):
    """@brief Воспроизвести все кадры с исходными временами.
    @param stage Этап, ноль для штатного алгоритма. @param key Код записи.
    @return Нет. При пропуске экспозиции или несовпадении контроля завершает проверку.
    """
    source = DATA / 'runs' / ('pc17_deploy_'+key)
    ref = json.loads((source/'summary.json').read_text())
    flight = ROOT.parents[1] / 'video/flights' / ref['flight']
    cache = DATA / '_cache' / flight.name
    dest = LOG / f's{stage}_{key}'
    dest.mkdir(exist_ok=True)
    crops = LOG / (key+'.y5')
    frames = DATA/'runs'/('p17rv_both_'+key)/'frames.y128'
    count = ref['processed_frames']
    if crops.stat().st_size != count*184*156*5 or frames.stat().st_size != count*(128*72+24):
        raise ValueError('Неверная длина кэша')
    exe = Path(os.getenv('REPLAY',ROOT/'desktop/build/vo_replay'))
    cmd = [exe,flight/'vo.cfg',cache/'meta.txt',cache/'laser.txt','--mode','phase',
           '--phase-study','both','--gyro',source/'gyro.txt','--usb-128',*ref['overrides']]
    env = dict(os.environ,VO_CROPS=str(crops),VO_FIVE_STAGE=str(stage))
    out = dest/'metric.csv'
    with frames.open('rb') as video, out.open('wb') as result, (dest/'err').open('wb') as err:
        subprocess.run(cmd,stdin=video,stdout=result,stderr=err,cwd=dest,env=env,check=True)
    with out.open() as file:
        rows = list(csv.DictReader(file))
    if len(rows)!=count:
        raise ValueError('Потеря экспозиций')
    if stage == 0:
        with (DATA/'pyr_src21'/key/'metric.csv').open() as original:
            for i,(r,q) in enumerate(zip(rows,csv.DictReader(original),strict=True)):
                diff = {k:(r[k],q[k]) for k in r if k!='ms' and r[k]!=q[k]}
                if diff:
                    raise ValueError((key,i,diff))
    stats = evaluate(flight,cache,ref['segments'],rows)
    (dest/'stats.json').write_text(json.dumps(stats,indent=2))
    full = stats.pop('FULL')
    worst = max(max(s['end_err_pct'],s['rmse_pct']) for s in stats.values())
    print(stage,key,count,full['rmse_m'],full['end_err_m'],sum(s['pass_3pct'] for s in stats.values()),worst,full['ms_p95'],flush=True)


if __name__=='__main__':
    for k in sys.argv[2:] or ['16','10','04','022','023']:
        replay(int(sys.argv[1]),k)
