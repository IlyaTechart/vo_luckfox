"""@file run.py
@brief Повтор IMX290 с выбранной частотой. Запуск: python run.py каталог_полёта шаг.
"""
import argparse
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'tools'))
from webui.flight_timing import log_rows, measurement_time, interpolate, recorded_frames


def metadata(flight, out):
    """@brief Связать кодер с телеметрией экспозиции. Пропущенную бортом позу получить из MAVLink."""
    frames = list(log_rows(flight / 'frames.csv'))
    captures = recorded_frames(flight, frames, index_tail=True)
    heights = {r['frame']: r['frame_fc_m'] for r in log_rows(flight / 'track.csv')}
    cfg = dict(line.split('#')[0].split() for line in (flight / 'vo.cfg').read_text().splitlines()
               if line.split('#')[0].strip())
    for key in ('-mav-yaw', '-mav-tilt', '-mav-yaw-sign', '-mav-roll-sign', '-mav-pitch-sign'):
        if cfg[key] != '1':
            raise ValueError('Требуется записанный профиль IMX290 с положительными знаками осей')
    offset = float(cfg['-track-h0'])
    sensors = {'ATT': [], 'POS': []}
    for row in log_rows(flight / 'mav.csv'):
        kind, t = row['msg'], measurement_time(row)
        if t is not None and kind in sensors:
            keys = ('roll_deg','pitch_deg','yaw_deg') if kind == 'ATT' else ('alt_rel_m',)
            sensors[kind].append((t,int(row['sync_epoch']),[float(row[k]) for k in keys]))
    for samples in sensors.values():
        samples.sort()
    epochs = {p[1] for p in sensors['ATT']}
    if len(epochs) != 1:
        raise ValueError('Повтор рассчитан на один непрерывный сеанс контроллера')
    with (out / 'meta.txt').open('w') as f:
        for i, r in enumerate(captures):
            t = int(r['capture_ns']) * 1e-9
            if 'sync_valid' in r:
                angles = [float(r[k] or 'nan') for k in ('roll_deg','pitch_deg','yaw_deg')]
                sync = r['sync_valid'] == '1'
                age = float(r['mav_age_ms'] or 'nan') - float(r['ms_vo'])
                valid = math.isfinite(angles[0]) and (sync or 0 <= age < 200)
                tilt_t = t if sync else float(r['att_receive_t'])
                epoch = int(r['sync_epoch'])
            else:
                angles = interpolate(sensors['ATT'], t, .2, angular=True)
                valid = angles is not None
                angles = angles or [math.nan]*3
                epoch, tilt_t = next(iter(epochs)), t
            height = heights.get(r['frame'])
            if height is None:
                pos = interpolate(sensors['POS'], t, .5)
                height = max(.1,pos[0]+offset) if pos else math.nan
            print(i, r['frame'], f'{t:.9f}', int(valid), *angles, height, epoch, tilt_t, file=f)
    with (out / 'laser.txt').open('w') as f:
        for r in log_rows(flight / 'range.csv'):
            if r['result'] in ('ok','no_value') and r['ipc_sent'] == '1':
                print(f"{int(r['mono_ns'])*1e-9:.9f}", r['mm'], r['session'], r['seq'], file=f)
    return captures


def main():
    """@brief Декодировать исходную яркость выбранных экспозиций и проверить полноту выхода."""
    ap = argparse.ArgumentParser()
    ap.add_argument('flight', type=Path)
    ap.add_argument('stride', type=int, choices=(1,4))
    args = ap.parse_args()
    out = HERE / args.flight.name / str(args.stride)
    out.mkdir(parents=True, exist_ok=True)
    caps = metadata(args.flight,out)
    cmd = ['ffmpeg','-v','error','-threads','4','-i',str(args.flight/'video.mp4'),
           '-map','0:v:0','-vf',f"select='not(mod(n,{args.stride}))',extractplanes=y",
           '-fps_mode','passthrough','-pix_fmt','gray','-threads','1','-f','rawvideo','pipe:1']
    with subprocess.Popen(cmd,stdout=subprocess.PIPE) as decoder, (out/'metric.csv').open('w') as f:
        try:
            subprocess.run([HERE/'replay',args.flight/'vo.cfg',out/'meta.txt',out/'laser.txt',str(args.stride)],
                           stdin=decoder.stdout, stdout=f, check=True)
        finally:
            decoder.stdout.close()
        if decoder.wait():
            raise RuntimeError('Ошибка декодирования')
    result = list(log_rows(out/'metric.csv'))
    assert [r['frame'] for r in result] == [r['frame'] for r in caps[::args.stride]]
    print(f'Шаг {args.stride}: обработано {len(result)} из {len(caps)}; '
          f'метаданные по MAVLink для {sum("sync_valid" not in r for r in caps[::args.stride])} кадров.')


if __name__ == '__main__':
    main()
