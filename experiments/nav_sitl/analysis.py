#!/usr/bin/env python3
"""@file analysis.py
@brief Анализ записей стенда без запуска SITL. Запуск python analysis.py runs --summary.
"""
import argparse
import csv
import html
import json
import math
import os
from pathlib import Path
from urllib.parse import quote

import numpy as np

SCENARIOS = {  ##< Обозначения сценариев сводки.
    'control':'Контроль VO', 'gps':'Только GPS', 'background':'VO в фоне',
    'original':'Исходные параметры', 'early':'С 20% пути', 'half':'С 50% пути',
    'return':'С возвратом GPS', 'turn':'В повороте', 'dropout':'Пауза VO',
    'offset':'Смещение GPS', 'loss':'Потеря GPS', 'repeat':'Повтор перехода',
}


def _csv(path):
    """@brief Прочитать строки CSV, включая пустой журнал без отправок."""
    if path.exists():
        with path.open(encoding='utf-8') as f:
            yield from csv.DictReader(f)


def _write(path, text):
    """@brief Публиковать результат одним переименованием."""
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(text, encoding='utf-8')
    tmp.replace(path)


def _link(out, target):
    """@brief Относительная ссылка на файл записи или отдельного прогона."""
    return quote(os.path.relpath(target, out), safe='/')


def _table(rows, width):
    """@brief Отсортировать временные ряды и сохранить последнюю запись дубликатов."""
    a = np.asarray(rows, float).reshape(-1, width)
    a = a[np.isfinite(a[:, 0])]
    if not len(a):
        return a
    a = a[np.argsort(a[:, 0], kind='stable')]
    return a[np.r_[np.diff(a[:, 0]) > 0, True]]


def _fc(out):
    """@brief Привязать DataFlash к экспозициям по фактическим часам SITL."""
    import delivery
    packets = []
    from pymavlink import mavutil
    logs = sorted((out / 'logs').glob('*.BIN'))
    clocks = _table([(r['sim_us'], r['t']) for r in _csv(out / 'clock.csv')], 2)
    if len(clocks) < 2 or not logs or np.any(np.diff(clocks[:, 1]) < 0):
        raise ValueError('Нет однозначной привязки clock.csv к BIN')
    rows, events, viso, innovations = [], [], [], []
    us_axis, t_axis = clocks.T.copy()
    sources, flags, rc, gps_flag = [], [], None, []
    primary = 0
    for f in logs:
        m = mavutil.mavlink_connection(str(f))
        kinds = ['MSG', 'RCIN', 'VISO', 'XKF1', 'XKFS', 'XKFD', 'XKF4']
        while (p := m.recv_match(type=kinds)) is not None:
            us = p.TimeUS
            if not clocks[0, 0] <= us <= clocks[-1, 0]:
                continue
            t = float(np.interp(us, us_axis, t_axis))
            kind = p.get_type()
            if kind == 'XKF4':
                primary = p.PI
            if getattr(p, 'C', primary) != primary:
                continue
            if kind == 'MSG' and any(q in p.Message for q in ('EKF', 'AHRS', 'GPS', 'PreArm')):
                events.append([t, 'MSG', p.Message])
            elif kind == 'VISO':
                viso.append(t)
                packets.append((t,delivery.signature(round(p.dt*1e6),[p.AngDX,p.AngDY,p.AngDZ],
                                                     [p.PosDX,p.PosDY,p.PosDZ],p.conf)))
            elif kind == 'XKFD':
                innovations.append(t)
            elif kind == 'XKF4':
                # AP_Nav_Common.h, Copter 4.5.4. Биты 0, 3/4 и запрет постоянной позиции (7).
                valid = bool((p.SS & 1) and (p.SS & 24) and not (p.SS & 128) and not p.FS)
                flags.append([t, valid])
                # В Copter 4.5.4 флаг может держаться до 4 с после последней успешной коррекции.
                flag = int(bool(p.SS & 8192))
                if not gps_flag or gps_flag[-1][1] != flag:
                    events.append([t, 'XKF4', 'using_gps = ' + str(flag)])
                gps_flag.append([t,flag])
            elif kind == 'XKF1':
                rows.append([t, p.PN, p.PE, p.VN, p.VE, p.Yaw])
            elif kind == 'XKFS':
                if not sources or sources[-1][1] != p.SS:
                    events.append([t, 'XKFS', 'SRC' + str(p.SS + 1)])
                sources.append([t, p.SS])
            elif kind == 'RCIN' and hasattr(p, 'C11'):
                level = 'HIGH' if p.C11 > 1700 else 'LOW' if p.C11 < 1300 else 'MID'
                if level != rc:
                    events.append([t, 'RC11', f'{level} · {p.C11} мкс'])
                    rc = level
        m.close()
    if (out/'vo_wire.bin').exists():
        _write(out/'delivery.json',json.dumps(delivery.compare(out,packets),indent=2))
    a = _table(rows, 6)
    valid = _hold(_table(flags, 2), a[:, 0]) == 1
    return a, valid, _table(sources, 2), events, np.array(viso), np.array(innovations), _table(gps_flag,2)


def _hold(a, t, gap=.35):
    """@brief Удержать последнее дискретное состояние до таймаута."""
    if not len(a):
        return np.full(len(t), np.nan)
    i = np.searchsorted(a[:, 0], t + 1e-7, side='right') - 1
    return np.where((i >= 0) & (t - a[i, 0] <= gap), a[i, 1], np.nan)


def _interp(a, t, gap=.35):
    """@brief Интерполяция только внутри непрерывного фрагмента."""
    if not len(a):
        return np.full((len(t), a.shape[1] - 1), np.nan)
    times = a[:, 0]
    j = np.searchsorted(times, t).clip(0, len(times) - 1)
    i = np.maximum(j - 1, 0)
    ok = ((times[j] - times[i] <= gap) | (times[j] == t)) & (t >= times[0]) & (t <= times[-1])
    result = np.array([np.interp(t, times, x) for x in a.T[1:]]).T
    result[~ok] = np.nan
    return result


def _norm(a):
    """@brief Длины двумерных векторов по строкам."""
    return np.linalg.norm(a, axis=1)


def _difference(a, gap):
    """@brief Покадровый шаг без соединения пропусков."""
    dt = np.diff(a[:, 0], prepend=np.nan)
    step = np.diff(a[:, 1:3], axis=0, prepend=np.nan)
    step[dt > gap] = np.nan
    return step, dt


def _rmse(error):
    """@brief Накопленный RMSE на равноправных отметках GPS."""
    ok = np.isfinite(error)
    count = np.cumsum(ok)
    return np.where(ok, np.sqrt(np.nancumsum(error**2) / np.maximum(count, 1)), np.nan)


def _phase(t, error, lo, hi, distance):
    """@brief Статистика на открытом справа интервале, без поправки на входную ошибку."""
    mask = (t >= lo) & (t < hi)
    ti, err = t[mask], error[mask]
    valid = np.isfinite(err)
    points = ti[valid]
    n = len(points)
    step = np.diff(t)
    period = float(np.median(step[step <= .6])) if np.any(step <= .6) else 0.
    # Каждый отсчёт описывает не более половины периода с каждой стороны.
    if n:
        gaps = np.r_[points[0]-lo-period/2, np.diff(points)-period, hi-points[-1]-period/2]
        gaps = np.maximum(gaps, 0.)
    else:
        gaps = np.array([hi-lo])
    pause = float(np.max(gaps))
    d = distance[mask]
    length = float(d[-1] - d[0]) if len(d) > 1 and np.all(np.diff(ti) <= .6) else None
    first = float(err[0]) if n and valid[0] and ti[0] - lo <= .3 else None
    last = float(err[-1]) if n and valid[-1] and hi - ti[-1] <= .3 else None
    coverage = max(0., 1.-gaps.sum()/max(hi-lo,1e-8)) if n else 0.
    return dict(samples=n, coverage=float(coverage), max_pause_s=pause, path_m=length,
                rmse_m=float(np.sqrt(np.mean(err[valid]**2))) if n else None,
                entry_m=first, exit_m=last, exit_t=float(ti[-1]) if last is not None else None,
                growth_m=last-first if None not in (first, last) else None,
                exit_pct=100*last/length if last is not None and length else None)


def _jump(ekf, t):
    """@brief Скачок скорости и остаток шага положения с учётом предыдущей скорости."""
    i = np.searchsorted(ekf[:, 0], t)
    if not 0 < i < len(ekf) or ekf[i, 0] - ekf[i-1, 0] > .35:
        return None
    p, q = ekf[i-1], ekf[i]
    return dict(position_m=float(np.linalg.norm(q[1:3]-p[1:3]-p[3:5]*(q[0]-p[0]))),
                velocity_ms=float(np.linalg.norm(q[3:5]-p[3:5])))


def _clean(x):
    """@brief Заменить пропуски числовых рядов на JSON null."""
    if isinstance(x, np.ndarray):
        return _clean(x.round(5).tolist())
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k:_clean(v) for k,v in x.items()}
    if isinstance(x, list):
        return [_clean(v) for v in x]
    return x


def _phases(t, lo, hi, distance, ev, ee, src, messages, viso, innovations, ekf):
    """@brief Отдельно рассмотреть фактическое переключение и намерение сценария."""
    edges = set()
    for i,(ti,value) in enumerate(src):
        if not i or src[i-1,1] != value:
            edges.add(float(ti))
        if i and ti-src[i-1,0]>.35:
            edges.update([float(src[i-1,0]+.351),float(ti)])
    if len(src) and hi > src[-1,0]+.35:
        edges.add(float(src[-1,0]+.351))
    bounds = [lo]+sorted(x for x in edges if lo < x < hi)+[hi]
    phases = []
    for a,b in zip(bounds,bounds[1:]):
        k = _hold(src, np.array([a]))[0]
        source = 'SRC' + str(1+int(k)) if np.isfinite(k) else '—'
        phase = dict(start=a, end=b, source=source,
                     vo=_phase(t, ev, a, b, distance), ekf=_phase(t, ee, a, b, distance),
                     viso=int(np.sum((viso >= a) & (viso < b))),
                     xkfd=int(np.sum((innovations >= a) & (innovations < b))),
                     fusing=any(a-.15 <= ts < b and 'fusing odometry' in msg.lower()
                                for ts, _, msg in messages),
                     jump_in=_jump(ekf, a) if a > lo else None,
                     jump_out=_jump(ekf, b) if b < hi else None)
        # XKFD регистрирует обновление данных. Это не подтверждение принятия каждого шага.
        phase['confirmed'] = bool(source == 'SRC3' and phase['viso'] and phase['xkfd'] and phase['fusing'])
        phases.append(phase)
    return phases


def _positions(raw, good, src, t):
    """@brief Не смешивать оценку до переключения и после него даже при интерполяции."""
    valid = raw[:,:3].copy()
    valid[~good,1:] = np.nan
    result = _interp(valid, t)
    if len(raw) and len(src):
        a = np.searchsorted(raw[:,0], t, side='right')-1
        b = np.searchsorted(raw[:,0], t).clip(0,len(raw)-1)
        states = _hold(src, raw[:,0])
        crosses = (states[a]!=states[b]) & (a!=b)
        # Когда позиция после смены уже исправлена, для конца предыдущего
        # этапа используем только последнюю точку той же фазы и её скорость.
        use = np.where(_hold(src,t)==states[a],a,b)
        dt = t-raw[use,0]
        ok = crosses & (np.abs(dt)<=.12) & (states[use]==_hold(src,t)) & good[use]
        result[crosses] = np.nan
        result[ok] = valid[use[ok],1:]+raw[use[ok],3:5]*dt[ok,None]
    return result


def _anchor(t, gps, vo, ekf, high):
    """@brief Однократное совмещение в первой общей точке до команды переключения."""
    end = high[0][0] if high else np.inf
    ok = np.isfinite(vo[:, 0]) & (t < end)
    joint = np.flatnonzero(ok & np.isfinite(ekf[:, 0]))
    first = np.flatnonzero(ok)
    index = joint[0] if len(joint) else first[0] if len(first) else None
    if index is not None:
        vo += gps[index] - vo[index]
    else:
        vo[:] = np.nan
    if len(joint):
        ekf += gps[index] - ekf[index]
    else:
        fallback = np.flatnonzero((t < end) & np.isfinite(ekf[:,0]))
        if len(fallback):
            j = fallback[0]
            ekf += gps[j] - ekf[j]
        else:
            ekf[:] = np.nan
    return float(t[index]) if index is not None else None, bool(len(joint))


def _gps_changes(flags, phases, events, hi):
    """@brief Проверить XKF4.SS по обе стороны каждого фактического перехода.
    @param flags Временной ряд бита 13. @param phases Фазы XKFS.
    @param events Все события. @param hi Конец окна. @return Флаги и временные отметки.
    """
    changes = [[t, int(msg[-1])] for t,kind,msg in events if kind=='XKF4']
    result = []
    for i,p in enumerate(phases):
        if p['source'] != 'SRC3':
            continue
        a,b = p['start'],p['end']
        before = _hold(flags,np.array([a-.0001]))[0]
        off = flags[(flags[:,0]>=a)&(flags[:,0]<b)&(flags[:,1]==0),0]
        later = phases[i+1] if i+1<len(phases) else None
        until = later['end'] if later and later['source']=='SRC1' else b
        back = flags[(flags[:,0]>=b)&(flags[:,0]<until)&(flags[:,1]==1),0]
        result.append(dict(src3_t=a, gps_before=bool(before==1),
                           gps_off_t=float(off[0]) if len(off) else None,
                           src1_t=b if until>b else None,
                           gps_return_t=float(back[0]) if len(off) and len(back) else None,
                           end_of_window=b>=hi))
    return changes,result


def report(out: Path) -> dict:
    """@brief Перестроить метрики, журнал событий и автономную страницу из готового прогона.
    @param out Каталог с manifest.json и временными рядами.
    @return Метрики с признаком полноты данных и подтверждения переключения.
    """
    out = Path(out).resolve()
    meta = json.loads((out/'manifest.json').read_text())
    lo,hi = float(meta['start']),float(meta['end'])
    high = meta.get('high') or []
    sitl = meta['mode'] == 'sitl'
    gps = _table([[r[k] for k in ('t','n','e')] for r in _csv(out/'gps.csv')], 3)
    gps = gps[np.isfinite(gps).all(axis=1)]
    gps_step, dt = _difference(gps, .6)
    gps_velocity = gps_step / dt[:, None]
    gps_speed = _norm(gps_velocity)
    mask = (gps[:, 0] >= lo) & (gps[:, 0] < hi)
    t, g = gps[mask, 0], gps[mask, 1:3]
    if len(t) < 2:
        raise ValueError('Нет двух валидных GPS в интервале')
    distance = np.nancumsum(_norm(gps_step[mask]))
    distance -= distance[0]
    rows = []
    for r in _csv(out/'frames.csv'):
        ok = r['mode'] in ('OK','TM_OK','0') and r.get('reason','') not in ('grf_wait','new_reference')
        if 'h' in r:
            ok = ok and math.isfinite(float(r['h']))
        rows.append([r['t'],r['x'],r['y'],r['yaw'],r['psi'],r['rotation'],ok])
    a = _table(rows, 7)
    valid = (a[:, 6] > 0) & np.isfinite(a).all(axis=1)
    prior = high[0][0] if high else hi
    init = np.flatnonzero(valid & (a[:,0] >= lo) & (a[:,0] < prior))
    offset = float(a[init[0],3]-a[init[0],4]+a[init[0],5]) if len(init) else np.nan
    sn,cs = np.sin(offset),np.cos(offset)
    north = cs*a[:,2]-sn*a[:,1]
    east = sn*a[:,2]+cs*a[:,1]
    track = np.column_stack([a[:,0],north,east])
    track[~valid,1:] = np.nan
    vo = _interp(track, t, .12)
    vyaw = np.rad2deg(_interp(np.c_[a[:,0],np.unwrap(np.nan_to_num(a[:,4]-a[:,5]+offset))],t,.12)[:,0]) % 360
    vyaw[~np.isfinite(vo[:,0])] = np.nan
    if sitl:
        raw, good, src, events, viso, innovations, gps_flag = _fc(out)
    else:
        raw,good,src,events,viso,innovations = (np.empty((0,6)),np.empty(0,bool),np.empty((0,2)),[],np.array([]),np.array([]))
        gps_flag = np.empty((0,2))
    ekf = _positions(raw,good,src,t)
    espeed = _norm(_interp(raw[:,[0,3,4]],t))
    eyaw = np.rad2deg(_interp(np.c_[raw[:,0],np.unwrap(np.deg2rad(raw[:,5]))],t)[:,0]) % 360
    anchor, joint = _anchor(t,g,vo,ekf,high)
    vo_speed = _norm(_difference(np.c_[t,vo],.6)[0]) / np.diff(t,prepend=np.nan)
    ev, ee = _norm(vo-g),_norm(ekf-g)
    phases = _phases(t,lo,hi,distance,ev,ee,src,events,viso,innovations,raw)
    selected = [p for p in phases if p['source']=='SRC3']
    accepted = [p for p in selected if p['confirmed']]
    gps_changes,gps_cycles = _gps_changes(gps_flag,phases,events,hi)
    status, warnings = 'ok', []
    audit = json.loads((out/'delivery.json').read_text()) if sitl and (out/'delivery.json').exists() else None
    if audit and (not audit['queue_matches'] or audit['out_of_order'] or
                  not audit['matched']==audit['wire']==audit['viso']):
        warnings.append('Часть пакетов не удалось однозначно сверить от очереди до VISO.')
    if not np.all(np.diff(t) <= .6) or t[0]-lo>.6 or hi-t[-1]>.6:
        warnings.append('В GPS есть пропуски более 0,6 с. Длина пути учитывает только непрерывные отрезки.')
    if anchor is None:
        warnings.append('Нет опоры VO до первого переключения.')
    if sitl and not joint:
        warnings.append('Нет общей достоверной позиции EKF3 и VO до перехода. Ряды сопоставлены с GPS по отдельности, если доступно.')
    for cycle in gps_cycles:
        if not cycle['gps_before']:
            warnings.append('Перед переходом в SRC3 нет подтверждения using_gps.')
        if cycle['gps_off_t'] is None:
            warnings.append('При SRC3 бит using_gps не сбросился в пределах наблюдения.')
        elif cycle['src1_t'] is not None and cycle['gps_return_t'] is None:
            warnings.append('После возврата SRC1 не обнаружено включение using_gps.')
    if sitl and not len(src):
        warnings.append('В логе отсутствует подтверждение набора источников XKFS.')
    if sitl and meta['scenario']!='gps' and not np.any((viso>=lo) & (viso<hi)):
        warnings.append('На этом участке нет VISO в журнале полётного контроллера.')
    if sitl and any(lo<=ts<hi and any(s in msg.lower() for s in ('unhealthy','attitude is bad','forced reset',
                    'ekf variance','stopped aiding','gps glitch'))
                    for ts, _, msg in events):
        warnings.append('Фильтр сообщал о сбое. Проверьте журнал событий.')
    if sitl and meta['profile']=='switch' and high:
        for start,end in high:
            active = [p for p in accepted if p['end'] > start and p['start'] < end]
            if not active:
                warnings.append('Нет совместного подтверждения SRC3, VISO, XKFD и сообщения о применении одометрии.')
            elif active[-1]['ekf']['exit_m'] is None:
                warnings.append('В конце интервала VO нет достоверной позиции EKF3.')
            if end < hi and not any(p['source']=='SRC1' and end-.3 <= p['start'] < hi for p in phases):
                warnings.append('Нет подтверждения возврата на SRC1.')
    if sitl and meta['profile']=='original' and selected:
        warnings.append('На исходных параметрах обнаружен неожиданный выбор SRC3.')
    if warnings:
        status='partial'
    deltas = [r for r in _csv(out/'delta.csv') if lo <= float(r['t']) < hi]
    metrics = dict(key=meta['key'],scenario=meta['scenario'],mode=meta['mode'],profile=meta.get('profile','original'),
                   range_mode=meta.get('range_mode'),speed=meta.get('speed'),
                   status=status,warnings=warnings,start=lo,end=hi,high=high,anchor=anchor,delivery=audit,
                   yaw_offset_deg=float(np.rad2deg(offset)),joint=joint,
                   vo=_phase(t,ev,lo,hi,distance),ekf=_phase(t,ee,lo,hi,distance),
                   phases=phases,src3=len(selected),confirmed=len(accepted),
                   gps_changes=gps_changes,gps_cycles=gps_cycles,
                   viso=int(np.sum((viso>=lo)&(viso<hi))),xkfd=int(np.sum((innovations>=lo)&(innovations<hi))),
                   delta=len(deltas),sent=sum(r['sent'] in ('1','True','true') for r in deltas))
    metrics = _clean(metrics)
    with (out/'events.csv').open('w',encoding='utf-8',newline='') as f:
        w=csv.writer(f)
        w.writerow(['t','type','message'])
        w.writerows(events)
    flight = Path(meta['flight'])
    preview = Path(__file__).parent/'cache'/str(meta['key'])/'preview.mp4'
    video = _link(out,preview if preview.is_file() else flight/'video.mp4')
    # Независимая проверка по тем же GPS-меткам без разбора HTML.
    np.savetxt(out/'tracks.csv',np.c_[t,distance,g,vo,ekf,ev,ee,_hold(gps_flag,t),_hold(src,t)],fmt='%.9f',
               header='t,distance_m,gps_n,gps_e,vo_n,vo_e,ekf_n,ekf_e,vo_error_m,ekf_error_m,using_gps,ss',
               comments='',delimiter=',')
    data = dict(metrics=metrics,t=t,d=distance,gps=g,vo=vo,ekf=ekf,
                rv=_rmse(ev),re=_rmse(ee),ev=ev,ee=ee,
                vg=gps_speed[mask],vv=vo_speed,ve=espeed,yv=vyaw,ye=eyaw,
                src=_hold(src,t),usingGPS=_hold(gps_flag,t),events=events,video=video,
                scenario=SCENARIOS.get(meta['scenario'], meta['scenario']))
    template = Path(__file__).with_name('report.html').read_text(encoding='utf-8')
    payload = json.dumps(_clean(data),ensure_ascii=False,allow_nan=False,separators=(',',':'))
    _write(out/'report.html',template.replace('__DATA__',payload.replace('<',r'\u003c')))
    _write(out/'metrics.json',json.dumps(metrics,indent=2,ensure_ascii=False,allow_nan=False))
    return metrics


def _compare(baseline, candidate):
    """@brief Сравнить совместные отрезки SRC3 при неизменном опорном GPS.
    @param baseline Пара каталог и результаты return.
    @param candidate Пара каталог и результаты повторного опыта.
    @return Расхождение оценок EKF на общей шкале или причина пропуска.
    """
    (path_a, ma), (path_b, mb) = baseline, candidate
    if any(ma.get(k)!=mb.get(k) for k in ('high','start','end','speed','profile','range_mode')):
        return {'reason':'Разные условия старта или временные окна'}
    if not ma['confirmed'] or not mb['confirmed']:
        return {'reason':'Переход не подтверждён в обоих опытах'}
    files=[p/'tracks.csv' for p in (path_a,path_b)]
    if not all(f.is_file() for f in files):
        return {'reason':'Пересоберите оба отчёта для сравнения треков'}
    a,b=[np.loadtxt(f,delimiter=',',skiprows=1,ndmin=2) for f in files]
    if not np.array_equal(a[:,:4],b[:,:4]):
        return {'reason':'Разные метки или опорные точки GPS'}
    # Для offset/loss вторая секунда после HIGH отделяет участок невозмущённого входа.
    t=a[:,0]
    window=np.zeros(len(a),bool)
    for start,end in ma['high']:
        window |= (t>=start+2.) & (t<end)
    both=window & (a[:,-1]==2) & (b[:,-1]==2)
    delta=_norm(a[:,6:8]-b[:,6:8])
    ok=both & np.isfinite(delta)
    if not np.any(ok):
        return {'reason':'Нет общего участка с достоверной позицией'}
    return dict(samples=int(ok.sum()), coverage=float(ok.sum()/window.sum()),
                rmse_m=float(np.sqrt(np.mean(delta[ok]**2))), max_m=float(np.max(delta[ok])),
                final_m=float(delta[ok][-1]),final_t=float(t[ok][-1]))


def summary(root: Path):
    """@brief Собрать указатель всех завершённых отчётов в каталоге.
    @param root Каталог запусков. @return Путь к получившемуся index.html.
    """
    root = Path(root).resolve()
    rows, pairs, folders = [], [], {}
    incomplete = sorted(root.rglob('incomplete.json')) + sorted(root.rglob('skipped.json'))
    for path in sorted(root.rglob('metrics.json')):
        page = path.with_name('report.html')
        if not page.exists() or path.with_name('incomplete.json').exists():
            continue
        m = json.loads(path.read_text())
        if 'phases' not in m:
            continue
        folders[path.parent] = m
        exits = [p['ekf']['exit_m'] for p in m['phases'] if p['confirmed']]
        cells = [m['key'],SCENARIOS.get(m['scenario'],m['scenario']),m['mode'],m['vo']['rmse_m'],m['ekf']['rmse_m'],
                 m['confirmed'], exits[-1] if exits else None, 'Проверить' if m['warnings'] else 'Данные есть']
        formatted = ['—' if x is None else f'{x:.2f}'.replace('.',',') if isinstance(x,float)
                     else html.escape(str(x)) for x in cells]
        cells_html = ''.join('<td>'+x+'</td>' for x in formatted)
        rows.append(f'<tr>{cells_html}<td><a href="{_link(root,page)}">Открыть ↗</a></td></tr>')
    for p,m in folders.items():
        if m['scenario'] not in ('repeat','offset','loss'):
            continue
        base = p.with_name('return')
        if base not in folders:
            continue
        cmp = _compare((base,folders[base]),(p,m))
        pairs.append(dict(key=m['key'],scenario=m['scenario'],**cmp))
    table=''
    if pairs:
        table='<section class="scroll"><h2>Чувствительность EKF3 к GPS</h2>'
        table+='<p>Сравнение с возвратом GPS на одинаковых отметках SRC3 со второй секунды после команды SF. Повтор показывает разброс без изменения сигнала.</p>'
        table+='<table><tr><th>Полёт</th><th>Сценарий</th><th>Общие точки</th><th>RMSE между треками, м</th><th>Максимум, м</th><th>Последняя пара, м</th></tr>'
        for rec in pairs:
            table+='<tr><td>'+html.escape(str(rec['key']))+'</td><td>'+SCENARIOS[rec['scenario']]+'</td>'
            if 'reason' in rec:
                table+='<td colspan="4">'+html.escape(rec['reason'])+'</td>'
            else:
                table+='<td>'+str(rec['samples'])+'</td>'
                table+=''.join('<td>'+f'{rec[k]:.2f}'.replace('.',',')+'</td>' for k in ('rmse_m','max_m','final_m'))
            table+='</tr>'
        table+='</table></section>'
    _write(root/'pairs.json', json.dumps(pairs,ensure_ascii=False,indent=2))
    if incomplete:
        table+='<section><h2>Пропуски и незавершённые прогоны</h2>'
        for f in incomplete:
            reason = json.loads(f.read_text()).get('reason','')
            table+='<p>'+html.escape(str(f.parent.relative_to(root))+' · '+reason)+'</p>'
        table+='</section>'
    style = Path(__file__).with_name('report.html').read_text().split('<style>')[1].split('</style>')[0]
    page = f"""<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>VO и EKF3 · Серия испытаний</title><style>{style}</style>
<main><small>ЛАБОРАТОРИЯ VO &nbsp; / &nbsp; ИСПЫТАНИЯ НА ПК</small>
<h1>Сравнение прогонов</h1><p>Отчётов · {len(rows)}. RMSE относится ко всему окну.
Выход из VO показывает ошибку в последней точке подтверждённого участка до возврата GPS.
Прочерк означает отсутствие достоверной оценки. Подтверждение применения VO не гарантирует
непрерывной работы фильтра. Модель дальномера указана в каждом отчёте.</p><section class="scroll"><table>
<thead><tr><th>Полёт</th><th>Сценарий</th><th>Режим</th><th>RMSE VO, м</th><th>RMSE EKF3, м</th>
<th>Переходов на VO</th><th>Выход из VO, м</th><th>Статус</th><th></th></tr></thead>
<tbody>{''.join(rows)}</tbody></table></section>{table}</main></html>"""
    _write(root/'index.html',page)
    return root/'index.html'


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path)
    parser.add_argument('--summary',action='store_true')
    args=parser.parse_args()
    print(summary(args.path) if args.summary else report(args.path)['status'])
