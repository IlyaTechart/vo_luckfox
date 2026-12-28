"""@file ground_check.py
@brief Парный тест доступности XY на стоянке и ложного нуля в изолированной модели.
Запуск из корня через unshare -Urn, см. README.md. Только SITL, без арминга.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import socket

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav
import sitl

LAB = Path(__file__).resolve().parent  # ///< Рабочая область стенда.
SWITCH = 2.0  # ///< Секунды модели после прогрева до фронта RC11.
END = 17.0  # ///< Длительность наблюдения от фронта, с.
PERIOD = 0.2  # ///< Шаг синтетического измерителя, с.
CASES = ('060-gap','060-ground','062-gap','062-ground','still-gap','still-zero',
         '060-liftgap','060-liftground','062-liftgap','062-liftground',
         'motion-valid','motion-frozen','motion-drop')  # ///< Только локальные тесты.


def episode(number):
    """@brief Взять времена и поля VISO последней попытки из DataFlash.
    @param number Номер Zero. @return Отрыв от RC11, пакеты, параметры.
    """
    folder = 'flight060_1225' if number == 60 else 'flight061_062_1225'
    log = mavutil.mavlink_connection(str(sitl.ROOT/'desktop/logs/external_nav'/folder/f'{number+38:08d}.BIN'))
    high, start, lift = False, None, None
    params, packets = {}, []
    try:
        while (m := log.recv_match(type=['RCIN','EV','VISO','PARM'])) is not None:
            kind = m.get_type()
            if kind == 'PARM':
                params[m.Name] = m.Value
            elif kind == 'RCIN':
                if m.C11 > 1800 and not high:
                    start, lift, packets = m.TimeUS, None, []
                high = m.C11 > 1800
            elif high and kind == 'EV' and m.Id == 28:
                lift = (m.TimeUS-start)*1e-6
            elif high and kind == 'VISO':
                packets.append(((m.TimeUS-start)*1e-6, round(m.dt*1e6),
                                [m.AngDX,m.AngDY,m.AngDZ],[m.PosDX,m.PosDY,m.PosDZ],m.conf))
    finally:
        log.close()
    if not (lift and packets and 0 < lift < packets[0][0]-packets[0][1]*1e-6 < END):
        raise ValueError('Не удалось выделить начальную паузу')
    if params['VISO_ORIENT'] != 0:
        raise ValueError('VISO записан с поворотом')
    return lift, packets, params


def cart(t):
    """@brief Гладкое движение горизонтальной тележки вдоль севера.
    @param t Секунды от фронта RC11. @return Координата, скорость и ускорение в СИ.
    """
    # За две секунды набираем 1 м/с, затем движемся с постоянной скоростью.
    u = t-6
    if u <= 0:
        return 0., 0., 0.
    if u >= 2:
        return u-1, 1., 0.
    w = math.pi/2
    return .5*(u-math.sin(w*u)/w), .5*(1-math.cos(w*u)), .5*w*math.sin(w*u)


def rise(t):
    """@brief Контрольный подъём на метр за три секунды с боковым переносом на полметра.
    @param t Секунды от условного отрыва. @return Путь, скорость и ускорение вверх.
    """
    if t <= 0 or t >= 3:
        return float(t >= 3), 0., 0.
    u = t/3
    return (u**3*(10-15*u+6*u*u), 10*u*u*(1-u)**2, 20/3*u*(1-u)*(1-2*u))


def scenario(case, source):
    """@brief Формировать пакеты только для проверки EKF3 в неподвижной модели или на тележке.
    @param case Сценарий. @param source Данные попытки. @return Расписание от RC11.
    """
    label, mode = case.split('-')
    lift, recorded, _ = source
    result = []
    for i in range(1,round(END/PERIOD)):
        t = round(i*PERIOD, 6)
        if mode.endswith('gap') or (mode.endswith('ground') and t >= lift) or (mode == 'drop' and t > 6):
            break
        dx = cart(t)[0]-cart(t-PERIOD)[0] if mode == 'valid' else 0.
        result.append((t,round(PERIOD*1e6),[0.]*3,[dx,0.,0.],85.))
    if mode.startswith('lift'):
        # Сохраняем расписание, длительность и качество из BIN, заменяем только
        # движение на согласованное с IMU модели. Координаты из GPS не используются.
        for t,dt,_,_,q in recorded:
            if t < END:
                dh = rise(t-lift)[0] - rise(t-lift-dt*1e-6)[0]
                result.append((t,dt,[0.]*3,[.5*dh,0.,-dh],q))
    elif label.isdigit():
        result.extend(p for p in recorded if p[0] < END)
    return result


def trial(case, out, source, speed):
    """@brief Задать движение извне и сохранить DataFlash без доступа к плате.
    @param case Сценарий. @param out Каталог. @param source Архив. @param speed Ускорение.
    @return Наблюдения по журналу.
    """
    moving = case.startswith('motion-')
    schedule = scenario(case, source)
    encoder = mav.MAVLink(None, srcSystem=1, srcComponent=197)
    index = 0

    def model(t):
        """@brief Данные модели. @param t Секунды симулятора. @return Состояние NED."""
        if '-lift' in case:
            h,v,a = rise(t-SWITCH-source[0])
            return dict(position=[.5*h,0.,-h],velocity=[.5*v,0.,-v],attitude=[0.,0.,0.],
                        imu=dict(gyro=[0.,0.,0.],accel_body=[.5*a,0.,-9.80665-a]))
        x, v, a = cart(t-SWITCH) if moving else (0.,0.,0.)
        return dict(position=[x,0.,0.],velocity=[v,0.,0.],attitude=[0.,0.,0.],
                    imu=dict(gyro=[0.,0.,0.],accel_body=[a,0.,-9.80665]))

    def bridge(t, us, sock):
        """@brief Подать очередное наблюдение в локальную модель.
        @param t Время стенда. @param us Часы SITL. @param sock SERIAL1 модели.
        """
        nonlocal index
        try:
            sock.recv(65536)
        except BlockingIOError:
            pass
        if index >= len(schedule) or t-SWITCH+1e-8 < schedule[index][0]:
            return
        if sock.getpeername() != ('127.0.0.1',5762):
            raise RuntimeError('Ожидается только внутренний порт SITL')
        encoder.seq = index % 256
        sock.sendall(encoder.vision_position_delta_encode(us,*schedule[index][1:]).pack(encoder))
        index += 1

    info = sitl.run(out,[-35.36,149.16,580.],model,0.,SWITCH+END+2,
                    [(SWITCH,SWITCH+END)],'switch',speed,bridge)
    if index != len(schedule) or info['exit_code'] != 0:
        raise RuntimeError((index,len(schedule),info['exit_code']))
    return analyze(case,out,source,schedule)


def analyze(case,out,source,schedule):
    """@brief Проверить применение входов по журналу SITL.
    @param case Сценарий. @param out Каталог. @param source Архив. @param schedule Пакеты.
    @return Сводка от фактической смены источника.
    """
    actual = json.loads((out/'params_actual.json').read_text())['readback']
    keys = ('FS_EKF_ACTION','FS_EKF_THRESH','RC11_OPTION','AHRS_EKF_TYPE','EK3_IMU_MASK')
    for k,v in source[2].items():
        if k in keys or k.startswith(('VISO_','EK3_SRC')):
            if k not in actual or not math.isclose(actual[k],v,abs_tol=1e-6):
                raise ValueError((k,v,actual.get(k)))
    path, = (out/'logs').glob('*.BIN')
    log = mavutil.mavlink_connection(str(path))
    records = []
    try:
        while (m := log.recv_match(type=['MSG','XKF1','XKF4','XKFS','VISO','XKFD','ARM','RCIN','VER'])):
            records.append(m)
    finally:
        log.close()
    def rows(key):
        """@brief Выборка DataFlash. @param key Имя. @return Подмножество."""
        return [m for m in records if m.get_type() == key]
    switch = next(x.TimeUS for x in rows('XKFS') if x.SS == 2)
    rc = next(x.TimeUS for x in rows('RCIN') if x.C11 > 1800)
    def ts(m):
        """@brief Секунды от выбора SRC3. @param m Запись. @return Время."""
        return round((m.TimeUS-switch)*1e-6,6)
    messages = [(ts(m),m.Message) for m in rows('MSG')]
    if (not any(t<0 and 'using GPS' in s for t,s in messages) or
            not any(t<0 and 'origin set' in s for t,s in messages) or
            any(m.ArmState for m in rows('ARM'))):
        raise RuntimeError(messages)
    v = rows('VISO')
    if len(v) != len(schedule):
        raise RuntimeError(('Потеря VISO',len(v),len(schedule)))
    for m,packet in zip(v,schedule):
        fields = [m.dt*1e6,m.AngDX,m.AngDY,m.AngDZ,m.PosDX,m.PosDY,m.PosDZ,m.conf]
        wanted = [packet[1],*packet[2],*packet[3],packet[4]]
        if not all(math.isclose(x,y,abs_tol=1e-6,rel_tol=1e-6) for x,y in zip(fields,wanted)):
            raise RuntimeError('Расхождение VISO')
    flags = [m for m in rows('XKF4') if 0 <= ts(m) < 16.5]
    if len(flags)<155 or any(b.TimeUS-a.TimeUS>160000 for a,b in zip(flags,flags[1:])):
        raise RuntimeError('Разрыв XKF4')
    gaps = [ts(m) for m in flags if not m.SS & 24]
    warnings = [t for t,s in messages if 0<=t<16.5 and 'EKF variance' in s]
    fused = [t for t,s in messages if 0<=t<16.5 and 'fusing odometry' in s]
    x = [m for m in rows('XKF1') if 0<=ts(m)<16.5]
    anchor = x[0]
    with (out/'xy.csv').open('w') as dest:
        writer = csv.writer(dest)
        writer.writerow(['s_from_src3','xy_valid','north_m','east_m','model_north_m','error_m'])
        for m in x:
            t = m.TimeUS*1e-6-sitl.WARMUP-SWITCH
            pos = cart(t)[0] if case.startswith('motion-') else 0.
            if '-lift' in case:
                pos = .5*rise(t-source[0])[0]
            n,e = m.PN-anchor.PN,m.PE-anchor.PE
            valid = bool(min(flags,key=lambda r:abs(r.TimeUS-m.TimeUS)).SS & 24)
            writer.writerow([ts(m),int(valid),n,e,pos,math.hypot(n-pos,e)])
    return dict(case=case,src_after_rc_s=(switch-rc)*1e-6,first_gap_s=gaps[:1],
                gap_samples=len(gaps),warning_s=warnings,first_fusion_s=fused[:1],
                VISO=len(v),XKFD=len(rows('XKFD')),xy_end=bool(flags[-1].SS&24),
                error_m=round(math.hypot(n-pos,e),3),true_m=round(pos,3),
                estimate_m=round(n,3),messages=messages)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tag')
    parser.add_argument('--speed',type=float,default=12)
    parser.add_argument('--cases',choices=CASES,nargs='+',default=CASES)
    args = parser.parse_args()
    if socket.if_nameindex()!=[(1,'lo')] or not args.tag.replace('_','').isalnum():
        raise SystemExit('Нужен изолированный стенд и новая метка прогона')
    folder = LAB/'runs'/args.tag
    folder.mkdir(exist_ok=False)
    archives = {n:episode(n) for n in (60,62)}
    for case in args.cases:
        source = archives[62 if case.startswith('062') else 60]
        result = trial(case,folder/case,source,args.speed)
        (folder/case/'check.json').write_text(json.dumps(result,indent=2))
        print({k:v for k,v in result.items() if k!='messages'},flush=True)
