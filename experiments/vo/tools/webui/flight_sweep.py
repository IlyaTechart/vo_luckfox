"""@file flight_sweep.py
@brief Параллельный перебор общего VO по записанному видео с моделью очереди RV1106."""
from contextlib import ExitStack
import csv
import itertools
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
from research import ROOT, flight, timeline, selected_indices, telemetry, vo_config
from flight_timing import log_rows, recorded_frames
from sweep_metrics import reference, evaluate

REPORTS = ROOT/'desktop/logs/flight_sweeps'
BINARY = ROOT/'desktop/build/flight_research'
RANGES = {'widths':(32,512,int), 'responses':(0,1,float), 'response_auto':(0,3.4028234e38,float), 'fdws':(80,960,int),
          'feigs':(1e-7,.1,float), 'rotations':(.1,90,float)}


def slots():
    """@brief Число доступных логических CPU с учётом affinity."""
    return len(os.sched_getaffinity(0))


def settings(data):
    """@brief Проверить план целиком до декодирования и запуска процессов."""
    def number(x,lo,hi,kind=float):
        value = float(x)
        if not math.isfinite(value) or not lo<=value<=hi or kind is int and not value.is_integer():
            raise ValueError(f'Значение {x} вне диапазона {lo}…{hi}')
        return kind(value)
    data = {'response_auto':[0], **data}
    variants = []
    for mode in dict.fromkeys(data['modes']):
        if mode not in ('phase','klt'):
            raise ValueError('Неизвестный метод')
        keys = ('widths','responses','response_auto') if mode=='phase' else ('fdws','feigs','rotations')
        columns = [dict.fromkeys(number(v,*RANGES[k]) for v in data[k]) for k in keys]
        if not all(columns):
            raise ValueError('Введите хотя бы одно значение каждого выбранного ключа')
        if len(variants) + math.prod(map(len, columns)) > 4096:
            raise ValueError('В одной серии помещается до 4096 вариантов. Разделите сетку ключей.')
        for values in itertools.product(*columns):
            variants.append(dict(mode=mode,**dict(zip(keys,values))))
    if not variants or not data['flights']:
        raise ValueError('Выберите запись и алгоритм')
    runs = []
    for record in data['flights']:
        d = flight(record['name'])
        if any(r['name']==d.name for r in runs):
            raise ValueError('Запись указана дважды')
        times,duration = timeline(d)
        aligned=recorded_frames(d,list(log_rows(d/'frames.csv')),index_tail=True)
        if len(times)>len(aligned) or (d/'video_index.csv').exists() and len(times)!=len(aligned):
            raise ValueError('Видео и индекс записи расходятся: '+d.name)
        start = number(record['start'],0,duration)
        end = duration if record.get('end') is None else number(record['end'],start,duration)
        selected_indices(times,duration,dict(start_sec=start,end_sec=end))
        runs.append(dict(name=d.name,start=start,end=end))
    return dict(flights=runs, variants=variants, workers=number(data.get('workers',slots()),1,slots(),int),
                imu=bool(data.get('imu',True)),mount=number(data.get('mount',0),-180,180))


def save(path, data):
    """@brief Опубликовать целый JSON для опрашивающего браузера."""
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data,allow_nan=False,ensure_ascii=False),encoding='utf-8')
    tmp.replace(path)


def prepare(record, work, mount):
    """@brief Подготовить общие пиксели исходного размера, время камеры и телеметрию один раз."""
    d = flight(record['name'])
    times,duration = timeline(d)
    frames = list(log_rows(d/'frames.csv'))
    recorded = recorded_frames(d,frames,index_tail=True)
    if len(times)>len(recorded) or (d/'video_index.csv').exists() and len(times)!=len(recorded):
        raise ValueError('Видео и индекс записи расходятся')
    idx = selected_indices(times,duration,dict(start_sec=record['start'],end_sec=record['end']))
    selected = recorded[idx[0]:idx[-1]+1]
    # На старых записях без mav.csv доступны углы и высота из frames.csv.
    meta = telemetry(selected,frames,0,d,'')
    if any(b[0]<=a[0] for a,b in zip(meta,meta[1:])):
        raise ValueError('Немонотонные метки камеры')
    with (work/'meta.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow('t roll yaw pitch alt ax ay az gx gy gz frame'.split())
        writer.writerows(meta)
    shape=json.loads(subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0',
        '-show_entries','stream=width,height','-of','json',str(d/'video.mp4')]))['streams'][0]
    w,h=shape['width'],shape['height']
    decoder=['ffmpeg','-nostdin','-v','error','-threads','3','-i',str(d/'video.mp4'),
             '-an','-vf',f"select=between(n\\,{idx[0]}\\,{idx[-1]})",'-fps_mode','passthrough',
             '-frames:v',str(len(meta)),'-pix_fmt','gray','-threads','1','-f','rawvideo','pipe:1']
    cfg=vo_config(d)
    if '-cam-hfov' not in cfg:
        cfg['-cam-hfov'] = vo_config(ROOT).get('-cam-hfov', 90.0)
    ref=reference(d,selected,meta,float(cfg.get('-track-h0',.3)),mount)
    return w,h,len(meta),cfg,ref,decoder


def start_worker(folder, variant, cfg, imu, width, height):
    """@brief Запустить общий VO в отдельном процессе с собственным трекером и очередью."""
    angles = int(imu)
    args = [variant['mode'], 5, variant.get('widths', 64), variant.get('responses', .2),
            angles, angles, angles, cfg.get('-mav-roll-sign', 1), cfg.get('-mav-pitch-sign', 1),
            cfg.get('-mav-yaw-sign', 1), cfg['-cam-hfov'], cfg.get('-track-h0', .3),
            0, .3, .03, variant.get('fdws', 320), variant.get('feigs', .0001),
            variant.get('rotations', 1.5), angles, 0, 'phase', 'klt']
    env = dict(os.environ, VO_TILT_FILTER_MS=cfg.get('-tilt-filter-ms', '20'),
               VO_PHASE_RESPONSE_AUTO=str(variant.get('response_auto', 0)),
               VO_PHASE_MIN_PSR=cfg.get('-phase-psr', '0'),
               VO_PHASE_MIN_OVERLAP=cfg.get('-phase-overlap', '0.5'),
               VO_PHASE_MIN_CROP=cfg.get('-phase-crop', '0.2'))
    return subprocess.Popen([str(BINARY), str(folder), *map(str, args), '--sweep-block',
                             str(width), str(height)], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, bufsize=0, env=env)


def kill_if_running(process):
    """@brief Освободить дочерний процесс при выходе по ошибке или сигналу."""
    if process.poll() is None:
        process.kill()
    process.wait()


def distribute(decoder, block, workers, frame_size, count, progress):
    """@brief Декодировать один блок для всех процессов, перезаписать после квитанций о чтении."""
    last_update = 0
    delivered = 0
    with subprocess.Popen(decoder, stdout=subprocess.PIPE, bufsize=0) as dec:
        try:
            while delivered < count:
                batch = min(16, count-delivered)
                size = batch * frame_size
                offset = 0
                while offset < size:
                    got = os.splice(dec.stdout.fileno(), block.fileno(), size-offset, offset_dst=offset)
                    if not got:
                        raise ValueError('Видео короче индекса записи')
                    offset += got
                for proc in workers:
                    proc.stdin.write(bytes([batch]))
                for proc in workers:
                    if proc.stdout.read(1) != bytes([1]):
                        raise ValueError('Трекер прервал чтение блока')
                delivered += batch
                if time.monotonic() - last_update > 1:
                    progress(delivered, count, len(workers))
                    last_update = time.monotonic()
            for proc in workers:
                proc.stdin.close()
            if dec.wait():
                raise ValueError('Ошибка декодирования видео')
        finally:
            kill_if_running(dec)


def run_record(dest, record, plan, state, work):
    """@brief Передать каждой партии общий блок кадров и опубликовать результаты её вариантов."""
    name = record['name']
    width, height, count, cfg, ref, decoder = prepare(record, work, plan['mount'])
    variants = plan['variants']
    limit = plan['workers']
    def progress(frame, total, workers):
        state['message'] = f'{name} · кадр {frame} / {total} · процессов {workers}'
        save(dest/'summary.json', state)

    with (work/'frames.gray').open('w+b') as block:
        for first in range(0, len(variants), limit):
            batch = list(enumerate(variants[first:first+limit], first))
            with ExitStack() as stack:
                workers = []
                for index, variant in batch:
                    folder = work/f'{name}_{index}'
                    folder.mkdir()
                    os.link(work/'meta.csv', folder/'meta.csv')
                    proc = stack.enter_context(start_worker(folder, variant, cfg, plan['imu'], width, height))
                    stack.callback(kill_if_running, proc)
                    workers.append(proc)
                distribute(decoder, block, workers, width*height, count, progress)
                for proc, (index, variant) in zip(workers, batch):
                    key = f'{name}_{index}'
                    path = work/key/'result.csv'
                    if proc.wait():
                        raise ValueError('Ошибка трекера для '+key)
                    rows = list(log_rows(path))
                    if len(rows) != count:
                        raise ValueError('Неполный результат '+key)
                    metrics, plot = evaluate(rows, ref)
                    save(dest/(key+'.json'), plot)
                    path.replace(dest/(key+'.csv'))
                    state['results'].append(dict(key=key, flight=name, variant=variant, **metrics))
                    save(dest/'summary.json', state)


def run_series(dest, plan):
    """@brief Сохранить план, ход расчёта и все завершённые варианты даже при остановке."""
    total = len(plan['variants'])*len(plan['flights'])
    state = dict(plan=plan, results=[], total=total, started=time.time(), status='Идёт')
    try:
        for record in plan['flights']:
            state['message'] = 'Подготовка '+record['name']
            save(dest/'summary.json', state)
            with tempfile.TemporaryDirectory(dir=dest) as tmp:
                run_record(dest, record, plan, state, Path(tmp))
        state.update(status='Готово', message='')
    except KeyboardInterrupt:
        state.update(status='Остановлено', message='Сохранены завершённые варианты.')
    except Exception as err:
        state.update(status='Ошибка', message=str(err))
        raise
    finally:
        save(dest/'summary.json', state)


if __name__ == '__main__':
    dest = Path(sys.argv[1])
    # Второй аргумент поддерживает уже запущенный до обновления веб-сервер.
    plan = json.loads(sys.argv[2]) if len(sys.argv)>2 else json.loads((dest/'plan.json').read_text())
    run_series(dest, plan)
