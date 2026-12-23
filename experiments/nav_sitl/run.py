#!/usr/bin/env python3
"""@file run.py
@brief Автономный стенд VO и EKF3 без плат. Из корня через tools/webui/.venv/bin/python experiments/nav_sitl/run.py --help.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import time

os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
import numpy as np
import bridge
import motion
import prepare

BASE = Path(__file__).resolve().parent  # ///< Рабочий каталог стенда.
KEYS = ('10','16','04','023','022')  # ///< Сначала длинные записи.
MATRIX = ('gps','early','half','return','turn','dropout')  # ///< Шесть основных сценариев.
EXTRA = ('control','background','original','offset','loss','repeat')  # ///< Контроль и парные испытания.


def digest(path):
    """@brief Контроль содержимого. @param path Файл. @return SHA-256."""
    with path.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()


def write_json(path, data):
    """@brief Атомарное сохранение. @param path Назначение. @param data Содержимое."""
    tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    tmp.replace(path)


def pack(video,cache,count):
    """@brief Сохранить только вход камеры до корреляции.
    @param video Исходный поток H.265. @param cache Папка записи. @param count Число экспозиций.
    @return Хеши исходника, упаковщика и кэша.
    """
    tool=BASE/'build-reference/vo_replay'
    path=cache/'frames.y12p'
    stamp=cache/'pack.sha256'
    hashes=[digest(video),digest(tool)]
    previous=[line.split()[0] for line in stamp.read_text().splitlines()] if stamp.exists() else []
    if previous[:2]!=hashes or not path.exists():
        tmp=path.with_suffix('.tmp')
        args=['ffmpeg','-nostdin','-loglevel','error','-threads','3','-i',video,
              '-vf','extractplanes=y','-fps_mode','passthrough','-pix_fmt','gray','-f','rawvideo','-']
        with tmp.open('wb') as dst, subprocess.Popen(args,stdout=subprocess.PIPE) as decoder:
            try:
                subprocess.run([tool,'--pack-128-center'],stdin=decoder.stdout,stdout=dst,check=True)
            finally:
                decoder.stdout.close()
            if decoder.wait():
                raise RuntimeError('Не удалось декодировать H.265')
        tmp.replace(path)
        previous=[]
    if path.stat().st_size != count*(24+128*72+184*156):
        raise ValueError('Нарушено соответствие индекса и Y12P')
    hashes.append(digest(path))
    if len(previous)>2 and previous!=hashes:
        raise ValueError('Изменился кэш камеры. Пересоздайте его в чистом каталоге')
    stamp.write_text(''.join(f'{h}  {f.name}\n' for h,f in zip(hashes,[video,tool,path])))
    return hashes


def cache_inputs(key):
    """@brief Проверка и подготовка неизменяемой части. @param key Полёт."""
    cache=BASE/'cache'/key
    cache.mkdir(parents=True,exist_ok=True)
    with (cache/'lock').open('w') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        meta=prepare.prepare(key,cache)
        meta['pack']=pack(Path(meta['flight'])/'video.h265',cache,meta['coverage']['camera']['count'])
        meta['imu_comparison']=motion.compare_imu(cache)
        write_json(cache/'inputs.json',meta)
        print('Подготовлено',key,meta['start'],meta['end'],flush=True)


def plan(out,scenario,lo,hi):
    """@brief Один раз выбрать точки по опорному пути, независимо от выхода VO.
    @param out Каталог данных. @param scenario Имя. @param lo Начало. @param hi Конец.
    @return Интервалы HIGH, отказа VO и вид возмущения GPS.
    """
    gps=np.loadtxt(out/'gps.csv',delimiter=',',skiprows=1)
    gps=gps[(gps[:,0]>=lo)&(gps[:,0]<=hi)]
    if len(gps)<10:
        raise ValueError('Слишком мало наблюдений GPS')
    t,n,e=gps.T
    ds=np.hypot(np.diff(n),np.diff(e))
    distance=np.r_[0.,np.cumsum(np.where(np.diff(t)<=.6,ds,0))]
    if distance[-1]<1:
        raise ValueError('Нет опорного пути')
    a,b,c=np.interp(distance[-1]*np.array([.2,.5,.75]),distance,t).tolist()
    high=[]; gaps=[]
    if scenario in ('early','half'):
        high=[[a if scenario=='early' else b,hi]]
    elif scenario in ('return','original','offset','loss','repeat','dropout'):
        high=[[a,c]]
        if scenario=='dropout':
            gaps=[[b,min(c,b+8.)]]
    elif scenario=='turn':
        # Изменение направления опорного пути на соседних двухсекундных отрезках.
        xy=np.array([n,e])
        before=xy-np.array([np.interp(t-2,t,v) for v in xy])
        after=np.array([np.interp(t+2,t,v) for v in xy])-xy
        norm=np.linalg.norm(before,axis=0)*np.linalg.norm(after,axis=0)
        angle=np.arccos(np.clip(np.sum(before*after,axis=0)/np.maximum(norm,1e-9),-1,1))
        ok=(t>lo+5)&(t<hi-12)&(norm>4)&(angle>np.deg2rad(20))
        if not np.any(ok):
            return None
        high=[[float(t[np.argmax(angle*ok)]),hi]]
    return high,gaps,scenario if scenario in ('offset','loss') else 'none'


def execute(args):
    """@brief Один процесс и один каталог результата. @param args Параметры командной строки."""
    key,scenario=args.flight,args.scenario
    cache=BASE/'cache'/key
    # Общая блокировка позволяет читать кэш параллельно, исключая его замену во время опыта.
    with (cache/'lock').open('r') as lock:
        fcntl.flock(lock,fcntl.LOCK_SH)
        _run_locked(args,cache)


def _run_locked(args,cache):
    """@brief Выполнить опыт на неизменяемых входах.
    @param args Параметры командной строки. @param cache Каталог подготовленных данных.
    """
    key,scenario=args.flight,args.scenario
    out=BASE/'runs'/args.tag/key/scenario
    out.mkdir(parents=True,exist_ok=False)
    try:
        for name in ('camera.csv','laser.csv','gyro.csv','imu.csv','gps.csv','inputs.json'):
            shutil.copyfile(cache/name,out/name)
        meta=json.loads((out/'inputs.json').read_text())
        lo,hi=meta['start'],meta['end']
        if args.duration:
            hi=min(hi,lo+args.duration)
        specs=plan(out,scenario,lo,hi)
        if specs is None:
            write_json(out/'skipped.json',dict(reason='Нет поворота с достаточным запасом времени'))
            print('Пропуск',key,scenario,flush=True)
            return
        high,gaps,fault=specs
        control=scenario=='control'
        begin=0. if control else max(0.,lo-5)
        meta.update(scenario=scenario,mode='control' if control else 'sitl',
                    profile='original' if scenario=='original' else 'switch',
                    start=lo,end=hi,begin=begin,high=high,gaps=gaps,gps_fault=fault,
                    range_mode=args.range_mode,speed=args.speed,latency_s=.020,
                    versions={str(p.relative_to(BASE.parent)):digest(p) for p in
                              [BASE.parent/'vo/vo.cfg',BASE/'build/vo_pc',BASE/'build/flight_controller',
                               *sorted(BASE.glob('*.py'))]})
        write_json(out/'manifest.json',meta)
        if control:
            with (out/'vo.log').open('xb') as log:
                subprocess.run(bridge.command(cache,'control',begin,hi,args.range_mode),
                               cwd=out,stderr=log,check=True,timeout=300)
        else:
            if [n for _,n in socket.if_nameindex()]!=['lo']:
                raise RuntimeError('Требуется изолированная сеть')
            result=bridge.joint(out,cache,meta,begin,args.speed,fault,gaps)
            write_json(out/'sitl_status.json',result)
        import analysis
        r=analysis.report(out)
        print(key,scenario,r['status'],'VISO',r['viso'],'подтверждено',r['confirmed'],flush=True)
    except BaseException as exc:
        write_json(out/'incomplete.json',dict(reason=repr(exc)))
        raise


def main():
    """@brief CLI для одиночных и серийных прогонов. @return Код завершения."""
    par=argparse.ArgumentParser(description=__doc__)
    par.add_argument('--flight',choices=(*KEYS,'all'),default='10')
    par.add_argument('--scenario',choices=(*MATRIX,*EXTRA,'matrix','checks'),default='return')
    par.add_argument('--speed',type=float,default=1.,help='Желаемое ускорение SITL')
    par.add_argument('--jobs',type=int,choices=range(1,9),default=1,help='Число независимых симуляторов')
    par.add_argument('--duration',type=float,help='Ограничить длину участка в секундах')
    par.add_argument('--range-mode',choices=('absolute','verified','legacy'),default='absolute')
    par.add_argument('--tag',default=time.strftime('%Y%m%d_%H%M%S'))
    par.add_argument('--worker',action='store_true',help=argparse.SUPPRESS)
    args=par.parse_args()
    if not re.fullmatch('[a-zA-Z0-9_-]+',args.tag) or not 0<args.speed<=200 or (
            args.duration is not None and not 10<=args.duration<=3600):
        par.error('Недопустимая метка, длительность либо ускорение')
    if args.range_mode=='legacy' and args.scenario!='control':
        par.error('Исторический ноль доступен только для control')
    if args.worker:
        if args.flight=='all' or args.scenario not in MATRIX+EXTRA:
            par.error('Для рабочего процесса нужен один полёт и один сценарий')
        execute(args)
        return 0
    keys=KEYS if args.flight=='all' else [args.flight]
    cases=MATRIX if args.scenario=='matrix' else EXTRA if args.scenario=='checks' else [args.scenario]
    tasks=[(k,c) for c in cases for k in keys]
    root=BASE/'runs'/args.tag
    for k,c in tasks:
        if (root/k/c).exists():
            par.error(f'Занят каталог {k}/{c}. Выбери другую метку --tag')
    for k in keys:
        cache_inputs(k)

    def launch(pair):
        """@brief Изоляция каждого экземпляра SITL. @param pair Ключ и сценарий. @return Код."""
        k,c=pair
        cmd=[sys.executable, str(BASE/'run.py'),'--worker','--flight',k,'--scenario',c,
             '--tag',args.tag,'--speed',str(args.speed),'--range-mode',args.range_mode]
        if args.duration:
            cmd+=['--duration',str(args.duration)]
        if c!='control':
            cmd=['unshare','-Urn','sh','-ec','ip link set lo up; exec "$@"','sh',*cmd]
        return subprocess.run(cmd).returncode

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        failures=sum(bool(rc) for rc in pool.map(launch,tasks))
    import analysis
    analysis.summary(root)
    print(root/'index.html', 'Ошибок выполнения', failures)
    return int(bool(failures))


if __name__=='__main__':
    sys.exit(main())
