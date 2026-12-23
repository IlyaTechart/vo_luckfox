"""@file check_parity.py
@brief Сверка адаптера VO с полнокадровым vo_replay на первых 235 с полёта 10.12.
Из корня после подготовки cache/10 запустить tools/webui/.venv/bin/python -B experiments/nav_sitl/tests/check_parity.py.
"""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp

import numpy as np

HERE = Path(__file__).resolve().parents[1]  ##< Каталог стенда.
END = 235.  ##< Проверяем прогрев, взлёт и начало движения, с видео.
sys.path.insert(0, str(HERE))
from bridge import ZERO, command
from prepare import prepare


def read_csv(path):
    """@brief Таблица по порядку экспозиций. @param path Путь. @return Строки с именами полей."""
    with path.open() as f:
        return list(csv.DictReader(f))


def inputs(out):
    """@brief Записать метаданные во входном формате vo_replay.
    @param out Каталог прогона с таблицами prepare. @return Число экспозиций.
    """
    gyro = read_csv(out / 'gyro.csv')
    first = 0
    with (out/'laser.txt').open('w') as laser:
        for r in read_csv(out/'laser.csv'):
            print(float(r['t'])+ZERO, r['mm'], r['session'], r['seq'], file=laser)
    with (out/'meta.txt').open('w') as meta, (out/'gyro.txt').open('w') as g:
        count = 0
        for r in read_csv(out/'camera.csv'):
            if float(r['t']) > END:
                break
            stamp = ZERO + float(r['t'])
            roll,pitch,yaw = [float(r[k]) for k in ('roll','pitch','yaw')]
            valid = math.isfinite(roll + pitch + yaw)
            # Вход vo_replay в градусах, выход prepare в радианах.
            print(count,r['frame'],stamp,int(valid),*map(math.degrees,(roll,pitch,yaw)),
                  r['fc_m'],r['epoch'],stamp,file=meta)
            samples = []
            while first < len(gyro) and float(gyro[first]['t']) + ZERO <= stamp:
                s = gyro[first]
                t = float(s['t']) + ZERO
                if t >= stamp-.2:
                    samples.append((t, s['y'], s['z']))
                first += 1
            print(count,stamp,len(samples),*(x for row in samples for x in row),file=g)
            count += 1
    return count


def run(out):
    """@brief Прогнать независимые пути от Full HD и от упакованных кадров Y12P.
    @param out Пустой каталог. @return Число кадров.
    """
    info = prepare('10', out)
    count = inputs(out)
    cache = HERE/'cache/10'
    # Сначала оба трекера получают одинаковый JC02. Второй запуск показывает,
    # что при подмене режима высоты оптический шаг остаётся тем же.
    for model in ('legacy','absolute'):
        target = out / model
        target.mkdir()
        for name in ('camera.csv','gyro.csv','laser.csv'):
            (target / name).symlink_to('../'+name)
        with (target/'adapter.log').open('w') as log:
            subprocess.run(command(cache,'control',0,END,model),cwd=target,stderr=log,check=True)
    decode = ['ffmpeg','-nostdin','-v','error','-threads','2','-i',Path(info['flight'])/'video.h265',
              '-map','0:v:0','-vf','extractplanes=y','-frames:v',str(count),'-fps_mode','passthrough',
              '-pix_fmt','gray','-threads','1','-f','rawvideo','pipe:1']
    replay = [HERE/'build-reference/vo_replay',HERE.parent/'vo/vo.cfg','meta.txt','laser.txt',
              '--gyro','gyro.txt','--phase-study','both']
    with (out/'reference.csv').open('w') as dst,(out/'replay.log').open('w') as log, \
            subprocess.Popen(decode, stdout=subprocess.PIPE,stderr=log,cwd=out) as dec:
        try:
            subprocess.run(replay,stdin=dec.stdout,stdout=dst,stderr=log,cwd=out,check=True)
        finally:
            dec.stdout.close()
        if dec.wait():
            raise RuntimeError('Ошибка FFmpeg, см. replay.log')
    return count


def compare(out, count, model):
    """@brief Проверить соответствие на уровне трекера до зависимости от модели высоты.
    @param out Два выхода на одинаковом интервале. @param count Ожидаемое число строк.
    @param model Режим адаптера, legacy или absolute.
    @return Сводка отклонений без подбора преобразований.
    """
    a,b = read_csv(out/model/'frames.csv'), read_csv(out/'reference.csv')
    if len(a) != count or len(b) != count:
        raise ValueError(f'Число кадров {len(a)}, {len(b)}, ожидалось {count}')
    if any(x['frame']!=y['frame'] or abs(float(x['t'])+ZERO-float(y['t']))>1e-8 for x,y in zip(a,b)):
        raise ValueError('Нарушен порядок экспозиций')
    result = dict(count=count,end=float(a[-1]['t']),vo_pc=model,vo_replay='LEGACY_JC02')
    for key,ref in [('px','px_x'),('py','px_y'),('psi','psi'),('response','resp'),
                    ('rotation','rotation_rad'),('h','h'),('x','x'),('y','y')]:
        left = np.array([float(row[key]) for row in a])
        right = np.array([float(row[ref]) for row in b])
        diff = np.abs(left-right)
        result[key] = dict(max_abs=float(np.nanmax(diff)), missing_mismatch=int(np.count_nonzero(
            np.isfinite(left)!=np.isfinite(right))))
    result['mode_mismatch'] = sum(row['mode'] != ('OK','PRED','LOST')[int(ref['mode'])]
                                  for row,ref in zip(a,b))
    result['mode_transitions'] = sorted(set(
        (row['mode'],row['reason'],('OK','PRED','LOST')[int(ref['mode'])],ref['reason'])
        for row,ref in zip(a,b) if row['mode'] != ('OK','PRED','LOST')[int(ref['mode'])]))
    result['laser_both'] = sum(x['reason']==y['reason']=='laser_confirmed' for x,y in zip(a,b))
    result['height_reason_mismatch'] = sum(x['reason']!=y['reason'] for x,y in zip(a,b))
    result['final_separation_m'] = math.hypot(*(float(a[-1][k])-float(b[-1][k]) for k in ('x','y')))
    # У vo_replay координаты до 4 цифр после запятой, у адаптера до 6.
    # Суммируем половины шага печати обоих файлов. Для %g учитываем порядок числа.
    limits = {'px':5.051e-5,'py':5.051e-5,'response':5.001e-5,'psi':5.1e-7,'rotation':5.1e-10}
    result['optical_ok'] = all(result[k]['max_abs']<=tol and not result[k]['missing_mismatch']
                               for k,tol in limits.items())
    result['metric_ok'] = (result['mode_mismatch']==0 and result['height_reason_mismatch']==0 and
                           all(result[k]['max_abs']<=tol and not result[k]['missing_mismatch']
                               for k,tol in [('x',1e-8),('y',1e-8),('h',5.51e-6)]))
    return result


if __name__ == '__main__':
    root = HERE/'runs/parity'
    root.mkdir(parents=True,exist_ok=True)
    out = Path(mkdtemp(dir=root))
    print(out,flush=True)
    count = run(out)
    result = {k:compare(out,count,k) for k in ('legacy','absolute')}
    text = json.dumps(result, indent=2, allow_nan=False)
    print(text)
    (out/'parity.json').write_text(text)
    if not all(s['optical_ok'] for s in result.values()):
        raise SystemExit("Оптический трек не воспроизведён")
    if not result['legacy']['metric_ok']:
        raise SystemExit("Не совпали метрические треки с одинаковым режимом высоты")
