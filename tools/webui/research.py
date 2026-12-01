"""@file research.py
@brief Стенд записей полёта: выбор кадров, синхронизация телеметрии, запуск C++ и выдача результатов.
"""
import bisect
import csv
import json
import math
import os
from pathlib import Path
import re
import statistics
import subprocess
import threading
import time
import uuid
import shutil
from functools import lru_cache
from flask import Blueprint, jsonify, request, send_from_directory, Response
from research_distance import compare_distance
from flight_names import LOCAL_FLIGHT
from flight_timing import log_rows, recorded_frames, measurement_time, interpolate

bp = Blueprint('research', __name__)
ROOT = Path(__file__).resolve().parents[2]  ##< Корень проекта.
CACHE = ROOT / 'tools/webui/.cache/research'  ##< Изолированные результаты прогонов.
FLIGHTS = ROOT / 'video/flights'  ##< Скачанные записи.
FC_LOGS = Path(os.environ.get('FC_LOGS', '/mnt/c/Users/q/Desktop/Visual Odometry/Logs_controller'))
LOCK = threading.Lock()  ##< Защита запуска одного вычислительного процесса.
REPLAY_CLIENT = None  ##< Только текущий клиент воспроизведения, для безопасной остановки.
REPLAY_STOP = threading.Event()  ##< Запрос остановки текущего replay.
STATE = {'running': False, 'msg': 'Готов к запуску', 'id': None}  ##< Состояние исследования.
BOARD_HOST = 'luckfox-usb'  ##< SSH-псевдоним платы для исследования по USB.
BOARD_IP = '172.32.0.93'  ##< Адрес соединения с вычислителем (TCP 9001).
SSH = ['ssh','-o','BatchMode=yes','-o','ConnectTimeout=3','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2']


def vo_config(directory):
    """@brief Прочитать параметры оптики и знаки углов из сохранённого vo.cfg."""
    result = {}
    path = directory/'vo.cfg'
    if path.is_file():
        for line in path.read_text().splitlines():
            tokens=line.partition('#')[0].split()
            if len(tokens)==2:
                result[tokens[0]]=tokens[1]
    return result


def flight_hfov(directory):
    """@brief Угол для повтора записи по профилю из её vo.cfg; старые записи сняты на VEYE."""
    cfg = vo_config(directory)
    raw = cfg.get('-camera') == 'imx290'
    key = '-cam-hfov-imx290' if raw else '-cam-hfov'
    if key in cfg:
        return float(cfg[key])
    return float(vo_config(ROOT).get(key, 83 if raw else 90))


def calculate(path, opts, keys):
    """@brief Запустить вычисления на ПК или плате; большие видео на плату не копируются.
    @param path кэш @param opts настройки @param keys порядок аргументов @return None.
    """
    global REPLAY_CLIENT
    cmd = [str(ROOT/'desktop/build/flight_research'),str(path)]+[str(opts[k]) for k in keys]
    masked = int(opts.get('masked',1))
    core = int(opts.get('core',0))
    env = dict(os.environ,VO_CORE=str(core),VO_PHASE_MASKED=str(masked),VO_PHASE_MIN_PSR='0')
    if opts.get('where','pc') == 'pc':
        if core:
            # Декодирование и общий VO идут сразу; несжатый фильм на диск не записывается.
            with open(path/'pc.log','wb') as log:
                decoder=subprocess.Popen(['ffmpeg','-v','error','-threads','1',
                    '-ss',str(max(0,opts['first_video_sec']-.00001)),
                    '-i',str(FLIGHTS/opts['name']/'video.mp4'),'-an','-vf','scale=960:540',
                    '-pix_fmt','gray','-fps_mode','passthrough','-frames:v',str(opts['frame_count']),
                    '-f','rawvideo','pipe:1'],stdout=subprocess.PIPE,stderr=log)
                try:
                    REPLAY_CLIENT=subprocess.Popen(cmd+['--raw-stdin'],stdin=decoder.stdout,
                        stdout=log,stderr=log,env=env)
                    decoder.stdout.close()
                    if REPLAY_STOP.is_set():
                        REPLAY_CLIENT.terminate()
                    code=REPLAY_CLIENT.wait(timeout=7200)
                    if code:
                        raise ValueError('Просмотр остановлен' if REPLAY_STOP.is_set() else 'Ошибка VO на ПК; см. pc.log')
                    if decoder.wait(timeout=10):
                        raise ValueError('Ошибка декодирования; см. pc.log')
                finally:
                    if REPLAY_CLIENT and REPLAY_CLIENT.poll() is None:
                        REPLAY_CLIENT.kill()
                        REPLAY_CLIENT.wait()
                    REPLAY_CLIENT=None
                    if decoder.poll() is None:
                        decoder.kill()
                        decoder.wait()
            return
        subprocess.run(cmd,check=True,capture_output=True,timeout=1800,env=env)
        return
    binary = ROOT/'build/flight_research'
    if not binary.is_file():
        raise ValueError('Сначала соберите flight_research для платы')
    status = subprocess.run(SSH+[BOARD_HOST,
        'if pidof vo vo_synth flight_research >/dev/null; then echo "BOARD_BUSY"; exit 2; fi; mkdir -p /userdata/research'],
        capture_output=True,timeout=10)
    if status.returncode:
        if b'BOARD_BUSY' in status.stdout:
            raise ValueError('Плата занята: остановите vo/стенд перед исследованием')
        raise ValueError('Нет доступа к плате по USB: '+status.stderr.decode(errors='replace')[-500:])
    subprocess.run(['scp','-q','-o','BatchMode=yes','-o','ConnectTimeout=3',str(binary),
                    BOARD_HOST+':/userdata/research/flight_research'],check=True,capture_output=True,timeout=60)
    command = f'exec env VO_CORE={core} VO_PHASE_MASKED={masked} VO_PHASE_MIN_PSR=0 /userdata/research/flight_research --listen'
    if opts.get('board_video'):
        command = f'exec env VO_CORE={core} VO_PHASE_MASKED={masked} VO_PHASE_MIN_PSR=0 /userdata/research/flight_research --listen-raw'
    with open(path/'board.log','wb') as log:
        server = subprocess.Popen(SSH+[BOARD_HOST,
            command],
            stdout=log,stderr=log)
        decoder = None
        try:
            STATE['msg'] = 'ПК декодирует MP4 → USB → одометрия на плате'
            extra = ['--metrics-only'] if opts.get('metrics_only') else []
            if REPLAY_STOP.is_set():
                raise ValueError('Просмотр остановлен')
            if opts.get('board_video'):
                # Ограниченная труба: декодер не накапливает весь фильм в RAM или на диске.
                decoder = subprocess.Popen(['ffmpeg','-v','error','-threads','1',
                    '-ss',str(max(0,opts['first_video_sec']-0.00001)),
                    '-i',str(FLIGHTS/opts['name']/'video.mp4'),'-an','-vf','scale=960:540',
                    '-pix_fmt','gray','-fps_mode','passthrough','-frames:v',str(opts['frame_count']),
                    '-f','rawvideo','pipe:1'],stdout=subprocess.PIPE,stderr=log)
            REPLAY_CLIENT = subprocess.Popen(cmd+['--board-stream' if opts.get('board_video') else '--board',BOARD_IP]+extra,
                stdin=decoder.stdout if decoder else None,stdout=log,stderr=log,env=env)
            if decoder:
                decoder.stdout.close()
            try:
                code=REPLAY_CLIENT.wait(timeout=7200)
                if code:
                    raise ValueError('Просмотр остановлен' if REPLAY_STOP.is_set() else 'Ошибка клиента платы: '+str(code))
            finally:
                if REPLAY_CLIENT.poll() is None:
                    REPLAY_CLIENT.kill()
                    REPLAY_CLIENT.wait()
                REPLAY_CLIENT=None
            if decoder and decoder.wait(timeout=10):
                raise ValueError('Ошибка декодирования MP4 на ПК; подробности в board.log')
            code = server.wait(timeout=40)
            if code:
                raise ValueError('Ошибка вычислителя платы: '+str(code))
        finally:
            if decoder and decoder.poll() is None:
                decoder.terminate()
                try:
                    decoder.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    decoder.kill()
                    decoder.wait()
            if server.poll() is None:
                server.terminate()
                try:
                    server.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()


def phase_summary(output, opts):
    """@brief Итоги измерений фазы на высоте до 10 м; отклик не является доказательством точности.
    @param output результаты @param opts пороги @return показатели либо пустой словарь.
    """
    data = [r for r in output if r['index']>0 and r['height'] is not None and 0<r['height']<=10
            and r['response'] is not None]
    if not data:
        return {}
    confident = [r for r in data if r['response']>=opts['response']]
    return {'frames':len(data),'height_min':min(r['height'] for r in data),'height_max':max(r['height'] for r in data),
            'confident':len(confident),'response_median':statistics.median(r['response'] for r in data),
            'phase_ms_avg':statistics.mean(r['phase_ms'] for r in data),
            'klt_ms_avg':statistics.mean(r['klt_ms'] for r in data if r['klt_ms'] is not None) if any(r['klt_ms'] is not None for r in data) else 0,
            'near_zero':sum(math.hypot(r['phase_dx'],r['phase_dy'])<.5 for r in confident)}


def rows(path):
    """@brief Прочитать CSV. @param path путь @return строки-словари."""
    return list(log_rows(path))


def finite(value):
    """@brief Число либо None для JSON. @param value поле @return конечное число либо None."""
    try:
        n = float(value)
        return n if math.isfinite(n) else None
    except (ValueError, TypeError):
        return None


def flight(name):
    """@brief Проверить имя и файлы записи. @param name имя @return папка записи."""
    if not isinstance(name, str) or not LOCAL_FLIGHT.fullmatch(name):
        raise ValueError('Некорректное имя записи')
    d = FLIGHTS / name
    if not (d / 'video.mp4').is_file() or not (d / 'frames.csv').is_file():
        raise ValueError('Нужны video.mp4 и frames.csv скачанного полёта')
    return d


@lru_cache(maxsize=16)
def video_clock(path, size, modified):
    """@brief Время каждого кадра на шкале плеера (кэш обновляется при изменении файла).
    @param path MP4 @param size размер @param modified mtime_ns @return (времена, длительность), с.
    """
    # Записи платы — H.264 в MP4: один видеопакет соответствует кадру. PTS читаются без декодирования
    # всего полёта; сортировка возвращает порядок показа и при наличии B-кадров.
    p = subprocess.run(['ffprobe','-v','error','-select_streams','v:0','-show_entries',
                        'packet=pts_time:format=start_time,duration',
                        '-of','json',str(path)],capture_output=True,check=True,timeout=60)
    data = json.loads(p.stdout)
    origin = float(data['format'].get('start_time',0))
    times = sorted(float(p['pts_time'])-origin for p in data['packets'])
    duration = float(data['format']['duration'])
    if len(times)<2 or any(b<=a for a,b in zip(times,times[1:])):
        raise ValueError('Некорректная временная шкала видео')
    return times,duration


def timeline(directory):
    """@brief Прочитать временную шкалу MP4. @param directory запись @return времена и длительность."""
    path = directory/'video.mp4'
    stat = path.stat()
    return video_clock(str(path),stat.st_size,stat.st_mtime_ns)


def sample_frames(times, duration, start, end, count):
    """@brief Выбрать N разных кадров равномерно по времени в заданном интервале плеера.
    @param times времена кадров @param duration длина видео @param start начало, с
    @param end конец, с (включительно) @param count N @return индексы кадров видео.
    """
    if not all(math.isfinite(v) for v in (start,end)) or not 0<=start<end<=duration+1e-6:
        raise ValueError('Укажите начало и конец в пределах длительности видео; конец должен быть позже начала')
    lo = bisect.bisect_left(times,start-1e-9)
    hi = bisect.bisect_right(times,end+1e-9)-1
    if count<2 or count>hi-lo+1:
        raise ValueError(f'В выбранном интервале {max(0,hi-lo+1)} кадров; N должно быть от 2 до этого числа')
    result = []
    for i in range(count):
        target = times[lo]+(times[hi]-times[lo])*i/(count-1)
        j = bisect.bisect_left(times,target,lo,hi+1)
        j = min((k for k in (j-1,j) if lo<=k<=hi),key=lambda k:abs(times[k]-target))
        # При переменном fps соседние цели могут попасть на один кадр — сохраняем уникальность.
        j = max(result[-1]+1 if result else lo,min(j,hi-(count-1-i)))
        result.append(j)
    return result


@bp.get('/api/research/range')
def range_info():
    """@brief Число доступных кадров в интервале плеера. @return JSON с границами и количеством."""
    try:
        times,duration = timeline(flight(request.args.get('name')))
        start,end = float(request.args['start_sec']),float(request.args['end_sec'])
        first,last = sample_frames(times,duration,start,end,2)
        return jsonify(ok=True,available=last-first+1,first=times[first],last=times[last])
    except (ValueError,TypeError,OSError,KeyError,subprocess.SubprocessError) as e:
        return jsonify(ok=False,msg=str(e)),400


def selected_indices(times, duration, opts):
    """@brief Независимый выбор: все кадры интервала исследования или N подряд от времени разбивки.
    @param times шкала видео @param duration длительность @param opts параметры @return индексы.
    """
    if opts.get('kind') == 'frames':
        start = opts['start_sec']
        first = bisect.bisect_left(times,start-1e-9)
        count = opts['count']
        if not math.isfinite(start) or start<0 or first+count>len(times):
            raise ValueError('От выбранного времени до конца видео недостаточно кадров для N')
        return list(range(first,first+count))
    first,last = sample_frames(times,duration,opts['start_sec'],opts['end_sec'],2)
    return list(range(first,last+1))


@bp.get('/api/research/sources')
def sources():
    """@brief Записи с видео и временными метками. @return JSON со списком."""
    out = []
    for d in sorted(FLIGHTS.glob('*'), reverse=True):
        try:
            flight(d.name)
            fr = recorded_frames(d, rows(d / 'frames.csv'), index_tail=True)
            if len(fr) >= 2:
                times,duration = timeline(d)
                if len(times)>len(fr) or (d/'video_index.csv').exists() and len(times)!=len(fr):
                    continue
                out.append({'name': d.name, 'frames': len(times), 'duration': duration, 'hfov': flight_hfov(d),
                            'unmatched_rows':len(fr)-len(times),
                            'board_duration':float(fr[len(times)-1]['t'])-float(fr[0]['t'])})
        except (ValueError, OSError, KeyError, subprocess.SubprocessError):
            continue
    return jsonify(sources=out, logs=sorted(p.name for p in FC_LOGS.glob('*.bin')),
                   full_report=(ROOT/'desktop/logs/full_flight_20261116/report.html').is_file())


@bp.get('/research-report/full-flight')
def full_flight_report():
    """@brief Автономный отчёт полного видео с GPS и ошибкой; расчёт выполняется исследовательским скриптом.
    @return HTML или 404 до завершения исследования.
    """
    return send_from_directory(ROOT/'desktop/logs/full_flight_20261116','report.html')


def bin_imu(path, directory):
    """@brief Свести IMU DataFlash с часами платы через GPS-время и TIME из mav.csv.
    @param path лог контроллера @param directory запись платы @return [(t, ax,ay,az,gx,gy,gz)].
    """
    from pymavlink import DFReader
    import contextlib
    import io
    offsets = [int(r['unix_us'])/1e6-measurement_time(r) for r in rows(directory/'mav.csv')
               if r['msg'] == 'TIME' and r['unix_us'] and int(r['unix_us'])>100000000000000
               and measurement_time(r) is not None]
    if not offsets:
        raise ValueError('В mav.csv нет TIME: автоматическая синхронизация .bin невозможна')
    times, data = [], []
    with contextlib.redirect_stdout(io.StringIO()):
        reader = DFReader.DFReader_binary(str(path), zero_time_base=False)
        while True:
            m = reader.recv_msg()
            if m is None:
                break
            if m.get_type() == 'GPS' and getattr(m, 'I', 0) == 0 and m.Status >= 3:
                times.append(315964800+m.GWk*604800+m.GMS/1000-18-m.TimeUS/1e6)
            if m.get_type() == 'IMU' and getattr(m, 'I', 0) == 0:
                data.append([m.TimeUS/1e6, m.AccX, m.AccY, m.AccZ, m.GyrX, m.GyrY, m.GyrZ])
    if not times or not data:
        raise ValueError('В .bin нужны GPS с временем и IMU первого датчика')
    offset = statistics.median(times)-statistics.median(offsets)
    return sorted([[r[0]+offset]+r[1:] for r in data])


def telemetry(fr, all_frames, shift, directory, logfile):
    """@brief Сопоставить кадрам ближайшие свежие показания, без переноса через обрывы.
    @param fr выбранные кадры @param all_frames журнал @param shift поправка времени, с
    @param directory папка полёта @param logfile .bin либо пусто @return метаданные кадров.
    """
    ts = [float(r['t']) for r in all_frames]
    synchronized = bool(all_frames and 'sync_valid' in all_frames[0])
    att_samples, pos_samples = [], []
    if synchronized:
        for item in rows(directory/'mav.csv'):
            sample_t = measurement_time(item)
            if sample_t is None or item['msg'] not in ('ATT', 'POS'):
                continue
            keys = ('roll_deg','yaw_deg','pitch_deg') if item['msg']=='ATT' else ('alt_rel_m',)
            values = [finite(item.get(key)) for key in keys]
            if any(v is None for v in values):
                continue
            samples = att_samples if item['msg']=='ATT' else pos_samples
            samples.append((sample_t, item.get('sync_epoch','0'), values))
        att_samples.sort(); pos_samples.sort()
    inertial = bin_imu(FC_LOGS/logfile, directory) if logfile else []
    its = [r[0] for r in inertial]
    result = []
    for r in fr:
        target = float(r['t'])+shift
        j = bisect.bisect_left(ts, target)
        candidates = [k for k in (j-1, j) if 0 <= k < len(ts)]
        k = min(candidates, key=lambda k: abs(ts[k]-target))
        s = all_frames[k]
        age = finite(s.get('mav_age_ms'))
        fresh = abs(ts[k]-target) <= .15 and age is not None and age < 200
        angles = [finite(s.get(key)) if fresh else None for key in ('roll_deg', 'yaw_deg', 'pitch_deg')]
        alt = finite(s.get('alt_rel_m')) if fresh else None
        if synchronized:
            angles = interpolate(att_samples,target,.2,angular=True) or [None]*3
            altitude = interpolate(pos_samples,target,.5)
            alt = altitude[0] if altitude else None
        imu = [None]*6
        if its:
            j = bisect.bisect_left(its, target)
            k = min((k for k in (j-1, j) if 0 <= k < len(its)), key=lambda k: abs(its[k]-target))
            if abs(its[k]-target) <= .1:
                imu = inertial[k][1:]
        result.append([float(r['t'])]+angles+[alt]+imu+[int(r['frame'])])
    if logfile and not any(r[5] is not None for r in result):
        raise ValueError('Выбранный .bin не перекрывает фрагмент по времени')
    return result


def run_task(task, opts):
    """@brief Извлечь точные кадры и вызвать общий C++ трекер в отдельном потоке.
    @param task идентификатор @param opts проверенные параметры @return None.
    """
    try:
        d = flight(opts['name'])
        all_frames = rows(d/'frames.csv')
        recorded = recorded_frames(d, all_frames, index_tail=True)
        times,duration = timeline(d)
        if len(times)>len(recorded) or ((d/'video_index.csv').exists() and len(times)!=len(recorded)):
            raise ValueError('Число кадров видео не совпадает с подтверждённым индексом записи')
        indices = selected_indices(times,duration,opts)
        count = len(indices)
        selected = [recorded[i] for i in indices]
        opts['unmatched_rows'] = len(recorded)-len(times)
        path = CACHE/task
        path.mkdir(parents=True)
        STATE['msg'] = 'Синхронизация журнала контроллера'
        meta = telemetry(selected, all_frames, opts['offset'], d, opts['log'])
        with open(path/'meta.csv', 'w') as f:
            writer = csv.writer(f)
            writer.writerow(['t','roll','yaw','pitch','alt','ax','ay','az','gx','gy','gz','frame'])
            writer.writerows(meta)
        opts['first_video_sec'] = times[indices[0]]
        opts['frame_count'] = count
        streaming=opts['kind']=='analysis' and (opts.get('board_video') or (opts.get('core') and opts['where']=='pc'))
        if streaming:
            opts['stream_video']=True
            opts['metrics_only'] = False
            (path/'sync.json').write_text(json.dumps({'video_times':[times[i] for i in indices], 'meta':meta, 'options':opts}))
            STATE.update(total=count,started=time.time(),board_video=True)
        STATE['msg'] = 'Извлечение кадров видео'
        if not streaming:
            selector = f'between(n\\,{indices[0]}\\,{indices[-1]})'
            # Фильтр в файле: даже тысячи выбранных кадров не переполняют аргументы командной строки.
            filter_path = path/'select.txt'
            filter_path.write_text(f'select={selector},scale=960:-2')
            # select использует порядковый номер декодированного кадра, а не время контейнера (при записи были пропуски).
            subprocess.run(['ffmpeg','-v','error','-threads','1','-i',str(d/'video.mp4'),'-filter_script:v',str(filter_path),
                            '-fps_mode','passthrough','-frames:v',str(count),str(path/'%06d.png')],
                           check=True, capture_output=True, timeout=240)
            if len(list(path.glob('[0-9]*.png'))) != count:
                raise ValueError('Видео и журнал различаются: не удалось извлечь все кадры')
        if opts.get('kind') == 'frames':
            output = [{'video_frame':k,'video_time':times[k],'frame':int(selected[i]['frame']),
                       't':meta[i][0], 'telemetry':dict(zip(
                           ['t','roll','yaw','pitch','alt','ax','ay','az','gx','gy','gz','frame'],meta[i]))}
                      for i,k in enumerate(indices)]
            result = {'frames':output,'options':opts}
            with open(path/'result.json','w') as f:
                json.dump(result,f,allow_nan=False)
            STATE.update(msg='Покадровая разбивка готова',breakdown=result)
            return
        STATE['msg'] = 'KLT и фазовая корреляция'
        keys = ['mode','height','phase_w','response','roll','pitch','yaw','roll_sign','pitch_sign','yaw_sign',
                'hfov','h0','still','acc_tol','gyro_tol','fdw','feig','rot_max','heading','auto_tune','low_algo','high_algo']
        calculate(path,opts,keys)
        output = []
        for i, r in enumerate(rows(path/'result.csv')):
            item = {k: v if k in ('algorithm','status','klt_status','masked_status') else finite(v) for k,v in r.items()}
            item['frame'] = int(selected[i]['frame'])
            item['video_frame'] = indices[i]
            item['video_time'] = times[indices[i]]
            item['telemetry'] = dict(zip(['t','roll','yaw','pitch','alt','ax','ay','az','gx','gy','gz','frame'], meta[i]))
            output.append(item)
        with open(path/'result.csv','w') as f:
            fields = [k for k in output[0] if k!='telemetry']
            writer = csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
            writer.writeheader()
            writer.writerows(output)
        result = {'frames':output,'options':opts,'summary':phase_summary(output,opts)}
        with open(path/'result.json','w') as f:
            json.dump(result,f,allow_nan=False)
        STATE.update(msg='Готово: '+('плата USB' if opts.get('where')=='board' else 'ПК'), result=result)
    except Exception as e:
        detail = (e.stderr or b'').decode(errors='replace')[-1000:] if isinstance(e,subprocess.CalledProcessError) else str(e)
        if not detail:
            detail = 'Ошибка вычислений. Подробности в board.log папки результата.'
        STATE.update(msg=detail, error=True)
    finally:
        with LOCK:
            STATE['running'] = False


@bp.post('/api/research/run')
@bp.post('/api/research/frames')
def run():
    """@brief Проверить настройки и начать прогон. @return JSON с идентификатором либо ошибкой."""
    try:
        body = request.get_json() or {}
        if not isinstance(body, dict):
            raise ValueError('Нужен объект настроек')
        directory = flight(body.get('name'))
        opts = {'name': body['name'], 'mode': body.get('mode','klt'), 'log':body.get('log',''),
                'kind':'frames' if request.path.endswith('/frames') else 'analysis', 'where':body.get('where','pc'),
                'board_video':body.get('where','pc')=='board' and body.get('board_video',True) is not False,
                'metrics_only':body.get('metrics_only') is True,'masked':int(bool(body.get('masked',True))),
                'core':int(bool(body.get('core',True)))}
        if opts['where'] not in ('pc','board'):
            raise ValueError('Неизвестное место вычислений')
        if opts['mode'] not in ('klt','phase','height'):
            raise ValueError('Неизвестный алгоритм')
        for key, default in [('low_algo','phase'),('high_algo','klt')]:
            opts[key] = body.get(key, default)
            if opts[key] not in ('phase','klt'):
                raise ValueError('Неизвестный алгоритм высотного диапазона')
        if opts['log'] and (not re.fullmatch(r'[\w. -]+\.bin',opts['log']) or not (FC_LOGS/opts['log']).is_file()):
            raise ValueError('Не найден лог контроллера')
        ranges = {'start_sec':(0,10000000,0),'end_sec':(0,10000000,10),'offset':(-60,60,0),'height':(0,10000,5),
                  'phase_w':(32,512,128),'response':(0,1,.2),'hfov':(1,170,flight_hfov(directory)),'h0':(0,100,.3),
                  'acc_tol':(.01,10,.3),'gyro_tol':(.001,3,.03),'fdw':(80,960,320),
                  'feig':(.0000001,.1,.0001),'rot_max':(.1,90,1.5)}
        if opts['kind']=='frames':
            ranges['count'] = (2,10000000,30)
        for k,(lo,hi,default) in ranges.items():
            v = float(body.get(k,default))
            if not math.isfinite(v) or not lo<=v<=hi:
                raise ValueError('Недопустимое значение '+k)
            if k in ('count','phase_w','fdw') and v != int(v):
                raise ValueError('Нужно целое число: '+k)
            opts[k] = int(v) if k in ('count','phase_w','fdw') else v
        times,duration = timeline(flight(opts['name']))
        selected_indices(times,duration,opts)
        for k in ('roll','pitch','yaw','still','heading','auto_tune'):
            opts[k] = int(bool(body.get(k,False)))
        for k in ('roll_sign','pitch_sign','yaw_sign'):
            opts[k] = -1 if str(body.get(k,1)) == '-1' else 1
        if opts['heading'] and not opts['yaw']:
            raise ValueError('Для курса пути от IMU включите курс контроллера')
        if opts['core'] and opts['still']:
            raise ValueError('Проверка покоя пока доступна только в сравнительном исследовании: отключите «Общий алгоритм vo»')
        if opts['still'] and not opts['log']:
            raise ValueError('Для определения покоя выберите .bin с IMU')
        if opts['kind']=='analysis' and not (ROOT/'desktop/build/flight_research').is_file():
            raise ValueError('Сначала соберите ПК-стенд: ./desktop/build.sh')
        with LOCK:
            if STATE['running']:
                return jsonify(ok=False,msg='Исследование уже выполняется'),409
            task = uuid.uuid4().hex
            REPLAY_STOP.clear()
            STATE.clear()
            STATE.update(running=True,msg='Запуск',id=task,error=False,where=opts['where'])
            threading.Thread(target=run_task,args=(task,opts),daemon=True).start()
        return jsonify(ok=True,id=task,msg='Исследование запущено')
    except (ValueError,TypeError,OSError,subprocess.SubprocessError) as e:
        return jsonify(ok=False,msg=str(e)),400


LIVE_CACHE = {}  ##< Последние показатели живого прогона, не более одного задания.


@bp.post('/api/research/stop')
def stop_replay():
    """@brief Остановить только текущий replay, не vo камеры. @return JSON."""
    if not STATE.get('running') or not STATE.get('board_video'):
        return jsonify(ok=False,msg='Нет активного просмотра'),409
    REPLAY_STOP.set()
    client=REPLAY_CLIENT
    if client is not None and client.poll() is None:
        client.terminate()
    return jsonify(ok=True)


def debug_frames(path):
    """@brief Найти опубликованные JPEG, исключая временные файлы до атомарного rename.
    @param path папка прогона @return кадры в порядке номера.
    """
    return sorted((p for p in path.glob('out_*.jpg') if re.fullmatch(r'out_[0-9]+\.jpg',p.name)),
                  key=lambda p:int(p.stem[4:]))


def live_snapshot(task):
    """@brief Готовый кадр, привязка ко времени записи и GPS; неполные CSV/JPEG не выдаются.
    @param task ID @return небольшой словарь для опроса браузером.
    """
    path = CACHE/task
    if not (path/'sync.json').is_file() or not (path/'result.csv').is_file():
        return None
    completed = debug_frames(path)
    if not completed:
        return None
    sync = json.loads((path/'sync.json').read_text())
    text = (path/'result.csv').read_text()
    records = list(csv.DictReader(text[:text.rfind('\n')+1].splitlines()))
    n = min(len(records),int(completed[-1].stem.split('_')[1]))
    if not n:
        return None
    now=time.time()
    if LIVE_CACHE.get('task')!=task:
        LIVE_CACHE.clear()
        LIVE_CACHE.update(task=task)
    latest=records[n-1]
    last_file=path/f'out_{n:06d}.jpg'
    clock=now if STATE.get('id')==task and STATE.get('running') else last_file.stat().st_mtime
    elapsed=max(0,clock-(path/'out_000001.jpg').stat().st_mtime)
    replay=float(latest['t'])-float(records[0]['t'])
    gps=None
    fix,fix_t=0,-1e30
    best=.25
    for r in rows(FLIGHTS/sync['options']['name']/'mav.csv'):
        t=float(r['t'])
        if r['msg']=='GPS': fix,fix_t=int(r['fix'] or 0),t
        if r['msg']=='POS' and fix>=3 and 0<=t-fix_t<2 and r['lat'] and r['lon']:
            age=abs(t-float(latest['t']))
            if age<=best:
                best=age
                gps={'lat':float(r['lat']),'lon':float(r['lon']),'t':t,'age':age}
    if now-LIVE_CACHE.get('distance_time',0)>5:
        samples=[{'t':float(r['t']),'x_m':finite(r['x_m']),'y_m':finite(r['y_m'])} for r in records[:n]]
        LIVE_CACHE.update(distance_time=now,distance=compare_distance(samples,FLIGHTS/sync['options']['name']/'mav.csv'))
    return {'frame':n,'total':len(sync['meta']),'video_time':sync['video_times'][n-1],
            'board_time':float(latest['t']),'algorithm':latest['algorithm'],'status':latest['status'],
            'fps':(n-1)/elapsed if elapsed>0 else 0,
            'speed':replay/elapsed if elapsed>0 else 0,'lag':max(0,elapsed-replay),
            'gps':gps,'distance':LIVE_CACHE.get('distance'), 'unmatched_rows':sync['options']['unmatched_rows']}


@bp.get('/api/research/live/<task>')
def live_state(task):
    """@brief Телеметрия живого просмотра. @param task ID @return JSON."""
    if not re.fullmatch(r'[a-f0-9]{32}',task):
        return '',404
    try:
        return jsonify(live_snapshot(task))
    except (OSError,ValueError,KeyError):
        return jsonify(None)


@bp.get('/research-live/<task>.mjpg')
def live_video(task):
    """@brief Последние готовые JPEG без ожидания конца прогона. @param task ID @return MJPEG."""
    if not re.fullmatch(r'[a-f0-9]{32}',task):
        return '',404
    def generate():
        """@brief Браузер получает только новые завершённые кадры; медленный клиент не тормозит плату."""
        last=None
        while True:
            files=debug_frames(CACHE/task)
            if files and files[-1]!=last:
                last=files[-1]
                try:
                    data=last.read_bytes()
                except OSError:
                    break
                yield b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n'
            if STATE.get('id')!=task or not STATE.get('running'):
                break
            time.sleep(.1)
    return Response(generate(),mimetype='multipart/x-mixed-replace; boundary=frame',headers={'Cache-Control':'no-store'})


@bp.get('/api/research/state')
def state():
    """@brief Состояние и результат текущего прогона. @return JSON."""
    with LOCK:
        return jsonify(STATE)


@bp.get('/api/research/distance/<task>')
def distance(task):
    """@brief Сравнить путь сохранённого результата с GPS, включая старые прогоны. @param task ID @return JSON."""
    if not re.fullmatch(r'[a-f0-9]{32}',task):
        return jsonify(available=False,reason='Неверный ID'),400
    try:
        result = json.loads((CACHE/task/'result.json').read_text())
        source = flight(result['options']['name'])
        return jsonify(compare_distance(result['frames'],source/'mav.csv'))
    except (OSError,ValueError,KeyError) as exc:
        return jsonify(available=False,reason='Сравнение недоступно: '+str(exc)),404


@bp.get('/researchfile/<task>/<file>')
def artifact(task,file):
    """@brief Кадры и CSV одного прогона. @param task ID @param file имя @return файл либо 404."""
    if not re.fullmatch(r'[a-f0-9]{32}',task) or not re.fullmatch(r'out_\d{6}\.jpg|\d{6}\.png|result\.csv|result\.json',file):
        return '',404
    return send_from_directory(CACHE/task,file)


@bp.post('/api/research/cache/clear')
def clear_cache():
    """@brief Удалить кэш одного прогона либо всех; блокировать удаление при обработке.
    @return JSON с удалёнными ID. Исходные записи вне CACHE не затрагиваются.
    """
    body = request.get_json() or {}
    if not isinstance(body,dict):
        return jsonify(ok=False,msg='Нужен объект параметров'),400
    all_runs = body.get('all') is True
    task = body.get('id','')
    if not all_runs and (not isinstance(task,str) or not re.fullmatch(r'[a-f0-9]{32}',task)):
        return jsonify(ok=False,msg='Некорректный идентификатор кэша'),400
    with LOCK:
        if STATE['running']:
            return jsonify(ok=False,msg='Дождитесь окончания обработки перед очисткой кэша'),409
        try:
            if CACHE.is_symlink():
                raise ValueError('Папка кэша не должна быть символической ссылкой')
            paths = list(CACHE.iterdir()) if all_runs and CACHE.exists() else [CACHE/task] if not all_runs else []
            removed = []
            for path in paths:
                if re.fullmatch(r'[a-f0-9]{32}',path.name) and path.is_dir() and not path.is_symlink():
                    shutil.rmtree(path)
                    removed.append(path.name)
                    if STATE.get('id') == path.name:
                        STATE.clear()
                        STATE.update(running=False,msg='Кэш очищен',id=None)
            return jsonify(ok=True,msg='Кэш очищен',removed=removed,all=all_runs)
        except (OSError,ValueError) as e:
            return jsonify(ok=False,msg='Не удалось очистить кэш: '+str(e)),400
