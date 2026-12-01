"""@file phase_buffer_experiment.py
@brief Воспроизводимый ПК-прогон буфера фазы: участок 210–220 с и полный полёт 007.
Запуск: tools/webui/.venv/bin/python tools/phase_buffer_experiment.py --out desktop/logs/ИМЯ.
GPS читается только после завершения обработки для оценки результатов.
"""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
import time
from collections import Counter
import numpy as np

ROOT = Path(__file__).resolve().parents[1]  ##< Корень проекта.
sys.path.insert(0,str(ROOT/'tools/webui'))
import research


def run(output, start, end):
    """@brief Подготовить телеметрию и передать декодированные кадры испытуемому коду.
    @param output папка @param start,end время MP4 @return кадры CSV и метки видео.
    """
    directory=research.flight('007_0101_1202')
    times,duration=research.timeline(directory)
    indices=research.selected_indices(times,duration,{'kind':'analysis','start_sec':start,'end_sec':end or duration})
    all_frames=research.rows(directory/'frames.csv')
    recorded=[r for r in all_frames if r.get('rec')=='1']
    meta=research.telemetry([recorded[i] for i in indices],all_frames,0,directory,'')
    output.mkdir(parents=True,exist_ok=False)
    with (output/'meta.csv').open('w') as stream:
        w=csv.writer(stream);w.writerow(['t','roll','yaw','pitch','alt','ax','ay','az','gx','gy','gz','frame']);w.writerows(meta)
    started=time.monotonic()
    command=[str(ROOT/'desktop/build/phase_buffer_probe'),str(output/'meta.csv'),str(output/'result.csv')]
    decoder_command=['ffmpeg','-v','error','-threads','1','-ss',str(max(0,times[indices[0]]-.00001)),
                     '-i',str(directory/'video.mp4'),'-an','-vf','scale=960:540','-pix_fmt','gray',
                     '-fps_mode','passthrough','-frames:v',str(len(indices)),'-f','rawvideo','pipe:1']
    with (output/'run.log').open('wb') as log:
        decoder=subprocess.Popen(decoder_command,stdout=subprocess.PIPE,stderr=log)
        try:
            with subprocess.Popen(command,stdin=decoder.stdout,stdout=log,stderr=log) as worker:
                decoder.stdout.close()
                if worker.wait(timeout=600):raise RuntimeError('Ошибка эксперимента')
            if decoder.wait(timeout=10):raise RuntimeError('Ошибка декодера')
        finally:
            if decoder.poll() is None:decoder.kill();decoder.wait()
    rows=research.rows(output/'result.csv')
    if len(rows)!=len(indices):raise RuntimeError('Число кадров не совпало')
    for r,i in zip(rows,indices):r['video_time']=times[i];r['video_frame']=i
    summary={'frames':len(rows),'wall_sec':time.monotonic()-started,'decoder':decoder_command,'command':command,
             'source_extra_timestamps':len(recorded)-len(times)}
    (output/'run.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    return rows


def distance(rows, variant):
    """@brief Оценить длины на прежней общей секундной сетке. @param rows кадры @param variant имя @return метрики."""
    samples=[{'t':float(r['t']),'x_m':float(r[variant+'_x']),'y_m':float(r[variant+'_y'])} for r in rows]
    return research.compare_distance(samples,ROOT/'video/flights/007_0101_1202/mav.csv')


def summarize(rows):
    """@brief Сводка качества/стоимости трёх вариантов. @param rows кадры @return словарь."""
    valid=[r for r in rows if r['base_status'] not in ('NO_HEIGHT','INIT')]
    result={'pairs':len(valid),'extra_comparisons':sum(int(r['calls'])==2 for r in rows),
            'max_comparisons':max(int(r['calls']) for r in rows),
            'mean_comparisons_per_pair':float(np.mean([int(r['calls']) for r in valid])),
            'base_ms':float(np.mean([float(r['base_ms']) for r in valid])),
            'buffer_ms':float(np.mean([float(r['base_ms'])+float(r['extra_ms']) for r in valid])),
            'ref_ages':dict(Counter(r['ref_age'] for r in rows if int(r['ref_age']))) }
    for variant in ('base','rescue','checked'):
        result[variant]={'status':dict(Counter(r[variant+'_status'] for r in rows)), 'distance':distance(rows,variant)}
    return result


def validate_baseline(rows, original_path):
    """@brief Сопоставить контроль с ранее выполненным общим tracker_update.
    @param rows полный эксперимент @param original_path CSV общего VO
    @return максимальное отличие и число разных статусов.
    """
    original=research.rows(original_path)
    if len(original)!=len(rows):raise RuntimeError('Для проверки нужен прежний полный VO replay')
    errors=[];statuses=0
    for a,b in zip(rows,original):
        if abs(float(a['t'])-float(b['t']))>1e-5:raise RuntimeError('Несовпадение меток времени')
        statuses+=a['base_status']!=b['status']
        if np.isfinite(float(a['base_x'])):
            errors.append(np.hypot(float(a['base_x'])-float(b['x_m']),float(a['base_y'])-float(b['y_m'])))
    result={'status_mismatches':statuses,'max_position_difference_m':float(max(errors))}
    if statuses or result['max_position_difference_m']>.001:raise RuntimeError('Контроль отличается от общего VO: '+str(result))
    return result


def local_errors(rows):
    """@brief Ошибка длины перемещения на каждом общем секундном интервале.
    Это не ошибка положения: направления здесь не сравниваются.
    @param rows полный прогон @return MAE/RMSE трёх вариантов в метрах на интервал.
    """
    gps=[];fix=0;fix_time=-np.inf
    for r in research.rows(ROOT/'video/flights/007_0101_1202/mav.csv'):
        t=float(r['t'])
        if r['msg']=='GPS':fix=int(r['fix'] or 0);fix_time=t
        if r['msg']=='POS' and fix>=3 and 0<=t-fix_time<2:
            lat,lon=float(r['lat']),float(r['lon'])
            if np.isfinite([lat,lon]).all():gps.append([t,lat,lon])
    gps=np.array(gps);xy=(gps[:,1:]-gps[0,1:])*np.pi/180*6378137
    xy[:,1]*=np.cos(gps[0,1]*np.pi/180)
    times=np.array([float(r['t']) for r in rows])
    poses={k:np.array([[float(r[k+'_x']),float(r[k+'_y'])] for r in rows]) for k in ('base','rescue','checked')}
    grid=np.append(np.arange(times[0],times[-1],1.),times[-1]);errors={k:[] for k in poses}
    for a,b in zip(grid[:-1],grid[1:]):
        values=[]
        for t,p in [(gps[:,0],xy),*[(times,p) for p in poses.values()]]:
            lo=max(0,np.searchsorted(t,a,side='right')-1);hi=min(len(t)-1,np.searchsorted(t,b,side='left'))
            if a<t[0] or b>t[-1] or np.any(np.diff(t[lo:hi+1])>.5) or not np.isfinite(p[lo:hi+1]).all():break
            endpoints=np.array([np.interp([a,b],t,p[:,j]) for j in range(2)])
            values.append(float(np.linalg.norm(endpoints[:,1]-endpoints[:,0])))
        if len(values)==4:
            for k,value in zip(poses,values[1:]):errors[k].append(value-values[0])
    return {k:{'intervals':len(e),'mae_m':float(np.mean(np.abs(e))),'rmse_m':float(np.sqrt(np.mean(np.square(e))))}
            for k,e in errors.items()}


def main():
    """@brief Выполнить короткий и полный прогоны; сохранить таблицу локальных ошибок."""
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--baseline',type=Path,help='Готовый полный result.csv общего VO с IMU; иначе будет новый прогон')
    args=parser.parse_args();args.out.mkdir(parents=True,exist_ok=False)
    short=run(args.out/'short',210,220)
    short_summary=summarize(short)
    print('SHORT',json.dumps(short_summary,ensure_ascii=False),flush=True)
    (args.out/'short/summary.json').write_text(json.dumps(short_summary,ensure_ascii=False,indent=2))
    full=run(args.out/'full',0,None)
    baseline=args.baseline
    if baseline is None:
        subprocess.run([sys.executable,str(ROOT/'tools/replay_vo.py'),'--imu','--out',str(args.out/'oracle')],check=True)
        baseline=args.out/'oracle/result.csv'
    summary={'short':short_summary,'full':summarize(full),'baseline_check':validate_baseline(full,baseline),
             'local_displacement_length_errors':local_errors(full)}
    sections=[]
    for start,end in [(0,120),(120,180),(180,210),(210,220),(220,240),(240,300),(300,360),(360,391)]:
        selected=[r for r in full if start<=r['video_time']<=end]
        section={'start':start,'end':end}
        for variant in ('base','rescue','checked'):
            d=distance(selected,variant);section.update({variant+'_'+k:d.get(k) for k in ('gps_m','vo_m','difference_pct','coverage_pct')})
        sections.append(section)
    summary['sections']=sections
    with (args.out/'sections.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(sections[0]));w.writeheader();w.writerows(sections)
    (args.out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False))
    print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':main()
