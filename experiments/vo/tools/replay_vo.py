"""@file replay_vo.py
@brief Повторить полёт на ПК общим алгоритмом vo, без PNG на входе и без платы.
Запуск: tools/webui/.venv/bin/python tools/replay_vo.py --mode height --imu
Метаданные синхронизируются так же, как во вкладке «Исследование полёта».
"""
import argparse
import csv
import json
import os
from pathlib import Path
import statistics
import subprocess
import sys
import time
from collections import Counter

ROOT = Path(__file__).resolve().parents[1]  ##< Корень проекта.
sys.path.insert(0, str(ROOT / 'tools/webui'))
import research


def main():
    """@brief Декодировать MP4 в трубу, обработать все кадры диапазона и сохранить CSV/итог."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flight', default='007_0101_1202')
    parser.add_argument('--mode', choices=['klt','phase','height'], default='height')
    parser.add_argument('--height', type=float, default=10)
    parser.add_argument('--phase-width', type=int, default=64)
    parser.add_argument('--start', type=float, default=0)
    parser.add_argument('--end', type=float)
    parser.add_argument('--imu', action='store_true', help='Использовать записанные roll/pitch/yaw; знаки +1')
    parser.add_argument('--debug', action='store_true', help='Сохранять отладочные JPEG (занимают место)')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    directory = research.flight(args.flight)
    times, duration = research.timeline(directory)
    indices = research.selected_indices(times,duration,{'kind':'analysis','start_sec':args.start,'end_sec':args.end or duration})
    all_frames = research.rows(directory/'frames.csv')
    recorded = research.recorded_frames(directory, all_frames)
    if len(times)>len(recorded) or ((directory/'video_index.csv').exists() and len(times)!=len(recorded)):
        raise ValueError('Для кадров видео не хватает меток rec=1')
    output = args.out or ROOT/'desktop/logs'/time.strftime('vo_core_%Y%m%d_%H%M%S')
    output.mkdir(parents=True,exist_ok=False)
    meta = research.telemetry([recorded[i] for i in indices],all_frames,0,directory,'')
    with (output/'meta.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(['t','roll','yaw','pitch','alt','ax','ay','az','gx','gy','gz','frame'])
        writer.writerows(meta)
    config = [args.mode,args.height,args.phase_width,.2,int(args.imu),int(args.imu),int(args.imu),
              1,1,1,research.vo_config(ROOT).get('-cam-hfov',90.0),.3,0,.3,.03,320,.0001,1.5,int(args.imu),0,'phase','klt']
    command=[str(ROOT/'desktop/build/flight_research'),str(output),*map(str,config),'--raw-stdin']
    env=dict(os.environ,VO_CORE='1',VO_PHASE_MIN_PSR='0',VO_METRICS_ONLY='0' if args.debug else '1')
    started=time.monotonic()
    with (output/'run.log').open('wb') as log:
        decoder=subprocess.Popen(['ffmpeg','-v','error','-threads','1','-ss',str(max(0,times[indices[0]]-.00001)),
            '-i',str(directory/'video.mp4'),'-an','-vf','scale=960:540','-pix_fmt','gray',
            '-fps_mode','passthrough','-frames:v',str(len(indices)),'-f','rawvideo','pipe:1'],stdout=subprocess.PIPE,stderr=log)
        try:
            with subprocess.Popen(command,stdin=decoder.stdout,stdout=log,stderr=log,env=env) as worker:
                decoder.stdout.close()
                if worker.wait(timeout=7200):
                    raise RuntimeError('VO завершился с ошибкой; см. run.log')
            if decoder.wait(timeout=10):
                raise RuntimeError('Ошибка декодирования; см. run.log')
        finally:
            if decoder.poll() is None:
                decoder.kill()
                decoder.wait()
    elapsed=time.monotonic()-started
    rows=research.rows(output/'result.csv')
    if len(rows)!=len(indices):
        raise RuntimeError('Не все кадры обработаны')
    samples=[{k:research.finite(row[k]) for k in ('t','x_m','y_m')} for row in rows]
    result={'flight':args.flight,'mode':args.mode,'imu':args.imu,'phase_width':args.phase_width,
            'frames':len(rows),'video_start':times[indices[0]],'video_end':times[indices[-1]],
            'telemetry_span_sec':meta[-1][0]-meta[0][0], 'wall_sec':elapsed,'pipeline_fps':len(rows)/elapsed,
            'tracker_ms_mean':statistics.mean(float(r['ms']) for r in rows),
            'status':dict(Counter(r['status'] for r in rows)),
            'algorithms':dict(Counter(r['algorithm'] for r in rows)),
            'extra_recorded_timestamps':len(recorded)-len(times),
            'distance':research.compare_distance(samples,directory/'mav.csv'),
            'command':command}
    (output/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False))
    print(json.dumps(result,ensure_ascii=False,indent=2))
    print('Результат:',output)


if __name__=='__main__':
    main()
