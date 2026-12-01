"""@file ecc_other_flights.py
@brief Парный слепой прогон штатного VO и фиксированного ECC на остальных полётах с GPS.
Из корня: tools/webui/.venv/bin/python experiments/method_comparison/ecc_other_flights.py КАТАЛОГ_СБОРКИ_REPLAY КАТАЛОГ_СБОРКИ_METHODS
"""
import csv
import json
import math
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / 'other_results'
sys.path.insert(0, str(ROOT / 'tools/webui'))
from flight_timing import log_rows, recorded_frames


def gps_rows(directory):
    """@brief Выбрать сырые GPS с 3D-фиксацией в порядке получения на плате."""
    return [(float(r['t']), float(r['lat']), float(r['lon'])) for r in log_rows(directory/'mav.csv')
            if r['msg'] == 'GPS' and int(r['fix'] or 0) >= 3
            and -90 <= float(r['lat']) <= 90 and -180 <= float(r['lon']) <= 180]


def decode(video, first, count, args, stdout=None):
    """@brief Передать программе ровно выбранные кадры в порядке декодирования и проверить обе стороны."""
    command = ['ffmpeg', '-nostdin', '-v', 'error', '-threads', '2', '-i', str(video), '-map', '0:v:0',
               '-vf', f'trim=start_frame={first}:end_frame={first+count}', '-vsync', '0',
               '-frames:v', str(count), '-threads', '1', '-pix_fmt', 'gray', '-f', 'rawvideo', 'pipe:1']
    with subprocess.Popen(command, stdout=subprocess.PIPE) as ff:
        try:
            subprocess.run(args, stdin=ff.stdout, stdout=stdout, check=True)
        finally:
            ff.stdout.close()
        if ff.wait():
            raise RuntimeError(f'Ошибка декодирования {video}')


def replay(job):
    """@brief Обработать один непрерывный фрагмент с углами и высотой; GPS координаты в трекеры не передаются."""
    directory, first, rows, control, methods, cfg, profile, hfov, tau = job
    dest = OUT / f'{directory.name}_{first}'
    dest.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as tmp:
        work = Path(tmp)
        meta = work/'input.csv'
        with meta.open('w') as out:
            csv.writer(out).writerows(rows)
        video = directory/'video.mp4'
        print(directory.name, 'кадры', first, len(rows), flush=True)
        with (dest/'baseline.csv').open('w') as out:
            decode(video, first, len(rows), [control/'baseline', meta, cfg], stdout=out)
        cache, pairs = work/'pixels', work/'pairs.csv'
        decode(video, first, len(rows), [methods/'prepare_pairs', meta, cache, pairs, hfov, tau])
        subprocess.run([methods/'ecc', cache, pairs, str(profile), str(len(rows)), dest/'ecc.csv'], check=True)
        for method in ('baseline','ecc'):
            output = list(log_rows(dest/f'{method}.csv'))
            if len(output) != len(rows) or any(int(r['frame']) != m[0] or abs(float(r['t'])-m[1])>1e-7
                                               for r,m in zip(output,rows)):
                raise RuntimeError(f'Нарушена привязка {directory.name} {method}')
        print('готов',dest.name,flush=True)


def main():
    """@brief Найти все независимые записи с общим временем видео, GPS, IMU и высоты."""
    control, methods = map(lambda x: Path(x).resolve(), sys.argv[1:])
    cfg = ROOT/'vo.cfg'
    settings = dict(line.split('#')[0].split()[:2] for line in cfg.read_text().splitlines()
                    if line.strip().startswith('-'))
    profile = json.loads((HERE/'results/selection.json').read_text())['choice']['ecc']
    jobs = []
    for directory in sorted((ROOT/'video/flights').iterdir()):
        if directory.name == '001_0101_1203' or not (directory/'mav.csv').exists():
            continue
        gps = gps_rows(directory)
        if len(gps) < 2:
            continue
        video = directory/'video.mp4'
        info = json.loads(subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0',
            '-show_entries','stream=nb_frames,width,height','-of','json',video]))['streams'][0]
        if (info['width'],info['height']) != (1920,1080):
            raise ValueError(f'Неподдерживаемая геометрия {video}')
        frames = recorded_frames(directory,list(log_rows(directory/'frames.csv')),index_tail=True)
        selected = []
        for i,r in enumerate(frames[:int(info['nb_frames'])]):
            t = float(r['t'])
            angles = [float(r.get(k) or 'nan') for k in ('roll_deg','pitch_deg','yaw_deg')]
            alt = float(r.get('alt_rel_m') or 'nan')
            if gps[0][0] <= t <= gps[-1][0] and all(map(math.isfinite, [alt,*angles])):
                h = max(.1,alt+float(settings['-track-h0']))
                selected.append((i,[int(r['frame']),t,*angles,h,h]))
        for _,group in groupby(enumerate(selected),lambda item: item[1][0]-item[0]):
            run = [r for _,r in group]
            jobs.append((directory, run[0][0], [r[1] for r in run], control, methods, cfg, profile,
                         settings['-cam-hfov'],settings['-tilt-filter-ms']))
    with ThreadPoolExecutor(max_workers=3) as pool:
        list(pool.map(replay,jobs))


if __name__ == '__main__':
    main()
