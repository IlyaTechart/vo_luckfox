"""@file sitl.py
@brief Изолированный ArduCopter 4.5.4 с внешней моделью JSON.
Вызывать run из одноразового сетевого пространства имён только с loopback.
"""
from contextlib import ExitStack
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import time

from pymavlink.dialects.v20 import ardupilotmega as mav
from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[2]  # ///< Корень основного проекта.
SNAPSHOT = ROOT / 'desktop/logs/external_nav/delta_1223/after.json'  # ///< Снимок без обращения к железу.
BINARY = Path.home() / '.cache/vo-luckfox/sf_sitl_454/arducopter'  # ///< Локальная сборка SITL.
WARMUP = 50  # ///< Неподвижная инициализация. В 4.5.4 начало GPS-слияния наблюдается на 41-й секунде.
STEP_US = 2500  # ///< Шаг физики и частота 400 Гц.
HOST = '127.0.0.1'  # ///< Внутри отдельного пространства имён.


def _prepare(out, profile):
    """@brief Оставить калибровки и ориентацию платы у модели.
    @param out Каталог прогона. @param profile original или switch.
    @return Фактические запрошенные значения параметров.
    """
    raw = Path(os.environ.get('VO_SITL_PARAMS', SNAPSHOT)).read_bytes()
    source = json.loads(raw)
    saved = {k: float(v[0]) for k, v in source.items()}
    keys = ('FRAME_CLASS', 'FRAME_TYPE', 'AHRS_EKF_TYPE', 'FLTMODE_CH', 'LOG_DISARMED',
            'GPS_TYPE', 'GPS_TYPE2', 'GPS_DELAY_MS', 'GPS_RATE_MS')
    cfg = {k: v for k, v in saved.items() if k.startswith(('EK3_', 'VISO_', 'RC11_', 'RCMAP_')) or k in keys}
    # GPS_INPUT соответствует типу приёмника установленного контроллера.
    if cfg.get('GPS_TYPE') != 14 or cfg.get('LOG_DISARMED') != 1:
        raise ValueError('Для стенда нужны GPS_TYPE=14 и LOG_DISARMED=1')
    if profile == 'switch':
        cfg.update(RC11_OPTION=90, EK3_SRC_OPTIONS=int(cfg['EK3_SRC_OPTIONS']) & ~1,
                   EK3_SRC3_POSXY=0, EK3_SRC3_VELXY=6, EK3_SRC3_YAW=1)
    elif profile != 'original':
        raise ValueError(profile)
    cfg.update(SERIAL1_PROTOCOL=2, SERIAL1_BAUD=115)
    (out/'sitl.parm').write_text(''.join(f'{k} {v:.9g}\n' for k,v in sorted(cfg.items())))
    (out/'params.json').write_text(json.dumps(dict(
        snapshot_sha256=sha256(raw).hexdigest(),
        source=saved, requested=cfg, excluded=sorted(set(saved)-set(cfg)),
        changed={k:[saved.get(k),v] for k,v in cfg.items() if v!=saved.get(k)}),
        sort_keys=True,indent=2))
    return cfg


def _verify(out, cfg):
    """@brief Сверить параметры по журналу после инициализации.
    @param out Каталог. @param cfg Ожидаемые значения. @return Расхождения.
    """
    bins = sorted((out/'logs').glob('*.BIN'))
    if not bins:
        raise RuntimeError('SITL не сохранил журнал DataFlash')
    log = mavutil.mavlink_connection(str(bins[0]))
    actual = {}
    while (p := log.recv_match(type='PARM')):
        actual[p.Name] = p.Value
    log.close()
    diff = {k: [v,actual.get(k)] for k,v in cfg.items()
            if k not in actual or not math.isclose(v,actual[k],abs_tol=1e-7,rel_tol=1e-6)}
    (out/'params_actual.json').write_text(json.dumps(dict(readback=actual, differences=diff),
                                                       sort_keys=True,indent=2))
    if any(k.startswith(('EK3_SRC','VISO_TYPE','GPS_TYPE','RC11_OPTION','AHRS_EKF_TYPE','SERIAL1_'))
           for k in diff):
        raise RuntimeError(f'Конфигурация SITL расходится с ожидаемой: {diff}')
    return diff


def _connect(port):
    """@brief Открыть локальный порт SITL при его появлении.
    @param port Номер порта. @return Сокет либо None.
    """
    try:
        s = socket.create_connection((HOST,port),timeout=1)
    except ConnectionRefusedError:
        return None
    s.settimeout(None)
    s.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
    return s


def _gps(link, us, origin, state, fault):
    """@brief Смоделировать отчёт GPS из NED, независимо от оценки фильтра.
    @param link Канал в SITL. @param us Время модели.
    @param origin Начало координат. @param state Модель. @param fault Вид сбоя.
    """
    lat, lon, alt = origin
    n,e,d = state['position']
    if fault == 'offset':
        e += 20.0
    ok = fault != 'loss'
    lat_scale = 6378137 * math.pi / 180
    lon_scale = lat_scale * math.cos(math.radians(lat))
    link.gps_input_send(us,0,0,100000000 + us//1000,2450,3 if ok else 0,
                        round((lat+n/lat_scale)*1e7),round((lon+e/lon_scale)*1e7),
                        alt-d,0.8,1.,*state['velocity'],.1,.5,.8,15 if ok else 0)


def _stationary(state):
    """@brief При старте учитывать проекцию тяжести на наклонённый корпус.
    @param state Первая точка. @return Состояние покоя для прогрева.
    """
    r,p,_ = state['attitude']
    g = 9.80665
    return dict(state, velocity=[0,0,0],imu=dict(gyro=[0,0,0],accel_body=[
        g*math.sin(p), -g*math.cos(p)*math.sin(r), -g*math.cos(p)*math.cos(r)]))


def run(out:Path, origin:list, motion, start:float, end:float, high:list,
        profile:str, speed:float, bridge, gps_fault:str='none') -> dict:
    """@brief Прогнать одно расписание RC11 без подключения к аппаратуре.
    @param out Чистый каталог прогона. @param origin Географическая опора.
    @param motion Функция от времени видео, с. @param start Начало движения.
    @param end Конец движения. @param high Интервалы высокого уровня SF.
    @param profile original или switch. @param speed Ускорение относительно ПК.
    @param bridge Обработчик (время видео, мкс SITL, неблокирующий сокет VO).
    @param gps_fault none, offset либо loss от двух секунд после HIGH до LOW.
    @return Статус и диагностические измерения.
    """
    if [name for _,name in socket.if_nameindex()] != ['lo']:
        raise RuntimeError('Разрешена только изолированная сеть unshare -Urn с loopback')
    if (not 0 < speed <= 200 or not 0 <= start < end < math.inf or
            gps_fault not in ('none','offset','loss') or any(not lo<hi for lo,hi in high)):
        raise ValueError('Некорректные параметры прогона SITL')
    out = Path(out).resolve()
    out.mkdir(parents=True,exist_ok=True)
    if any((out/name).exists() for name in ('logs','eeprom.bin','sitl.log','sitl.parm')):
        raise ValueError('Для каждого запуска нужен новый каталог')
    cfg = _prepare(out,profile)
    binary = Path(os.environ.get('VO_SITL_BINARY', BINARY)).resolve()
    still = _stationary(motion(start))
    home = ','.join(map(str,[*origin, math.degrees(still['attitude'][2]) % 360]))
    cmd = [str(binary),'--model','JSON','--home',home,'--defaults','sitl.parm',
           '-S','-w','--rc-in-port','5501','--sim-port-out','9002','--speedup',str(speed)]
    summary = dict(warmup=WARMUP, step_us=STEP_US, status=[], rc=[], profile=profile,
                   gps_fault=gps_fault, gps_changes=[],
                   sha256=sha256(binary.read_bytes()).hexdigest(),cmd=cmd)
    with ExitStack() as stack:
        fdm = stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        fdm.bind((HOST,9002))
        fdm.settimeout(5)
        rc = stack.enter_context(socket.socket(socket.AF_INET,socket.SOCK_DGRAM))
        log = stack.enter_context((out/'sitl.log').open('wb'))
        tlog = stack.enter_context((out/'telemetry.tlog').open('wb'))
        wire = None
        sim = subprocess.Popen(cmd,cwd=out,stdout=log,stderr=log)
        try:
            deadline = time.monotonic()+6
            while not (ctrl := _connect(5760)):
                if sim.poll() is not None or time.monotonic()>deadline:
                    raise RuntimeError('SITL не открыл SERIAL0, см. sitl.log')
                time.sleep(.025)
            stack.enter_context(ctrl)
            sender = mav.MAVLink(stack.enter_context(ctrl.makefile('wb',buffering=0)),
                                 srcSystem=254,srcComponent=190)
            parser = mav.MAVLink(None)
            parser.robust_parsing = True
            vo = None
            last,prev = -1,None
            previous_fault = 'none'
            encoder = json.JSONEncoder(separators=(',',':'),allow_nan=False)
            zero = time.monotonic()
            for index in range(1,math.ceil((end-start+WARMUP)*1e6/STEP_US)+1):
                data,addr = fdm.recvfrom(1024)
                magic,_,frame = struct.unpack_from('<HHI',data)
                if magic not in (18458,29569) or frame != last+1:
                    raise RuntimeError(f'Ошибка кадра SITL {last} → {frame}, magic {magic}')
                last = frame
                us = index*STEP_US
                t = start-WARMUP + us*1e-6
                state = still if t<start else motion(min(t,end))
                # Одни часы для JSON и MAVLink, без дополнительного сна внутри SITL.
                # SIM_JSON.cpp приводит dt*1e6 к целому. Малая добавка 10 пс исключает округление 2500 до 2499 мкс.
                packet = dict(timestamp=us*1e-6+index*1e-11,no_time_sync=True,**state)
                wire = ('\n'+encoder.encode(packet)+'\n').encode()
                if vo is None and index%20 == 0:
                    vo = _connect(5762)
                    if vo:
                        stack.enter_context(vo)
                        vo.setblocking(False)
                        summary['vo_start_us'] = us
                    elif us > 8_000_000:
                        raise RuntimeError('SITL не открыл SERIAL1')
                if vo is not None:
                    bridge(t,us,vo)
                if index%8 == 0:
                    val = 2000 if any(lo<=t<hi for lo,hi in high) else 999
                    if val!=prev:
                        summary['rc'].append([t,val])
                        prev = val
                    rc.sendto(struct.pack('<16H',1500,1500,1000,1500,1000,1500,999,1101,
                                          1503,1500,val,1500,1500,1500,1500,1500),(HOST,5501))
                if us%200000==0:
                    # Дать RC11 отработать до вмешательства в GPS. Фактический набор
                    # источников сверяется отдельно по XKFS.SS в журнале симулятора.
                    fault = gps_fault if any(lo+2<=t<hi for lo,hi in high) else 'none'
                    if fault!=previous_fault:
                        summary['gps_changes'].append([t,fault])
                        previous_fault = fault
                    _gps(sender,us,origin,state,fault)
                if us in (1000000,3000000):
                    sender.request_data_stream_send(1,1,0,10,1)
                try:
                    buf = ctrl.recv(65536,socket.MSG_DONTWAIT)
                except BlockingIOError:
                    buf = None
                if buf == b'':
                    raise RuntimeError('SITL закрыл SERIAL0')
                if buf:
                    for msg in parser.parse_buffer(buf) or []:
                        if msg.get_type()=='BAD_DATA':
                            summary['non_mav_bytes']=summary.get('non_mav_bytes',0)+len(msg.data)
                            continue
                        tlog.write(struct.pack('>Q',us)+msg.get_msgbuf())
                        if msg.get_type()=='HEARTBEAT':
                            if msg.base_mode & 128 or msg.autopilot!=3:
                                raise RuntimeError('Недопустимый режим SITL')
                            summary['heartbeat_us']=us
                        if msg.get_type()=='STATUSTEXT':
                            summary['status'].append([t,msg.text])
                delay = zero+us*1e-6/speed-time.monotonic()
                if delay>0:
                    time.sleep(delay)
                fdm.sendto(wire,addr)
            summary.update(wall_s=time.monotonic()-zero,sim_us=us)
            if us-summary.get('heartbeat_us',0)>3000000:
                raise RuntimeError('Нет свежего HEARTBEAT в SITL')
        finally:
            sim.terminate()
            # Сигнал SIGTERM обрабатывается снаружи цикла приёма JSON.
            # Разблокировать уже ожидающие обращения, чтобы закрыть BIN штатно.
            fdm.settimeout(.05)
            for _ in range(16):
                if sim.poll() is not None or wire is None:
                    break
                try:
                    _,peer=fdm.recvfrom(1024)
                    packet['timestamp']+=STEP_US*1e-6+1e-11
                    fdm.sendto(('\n'+encoder.encode(packet)+'\n').encode(),peer)
                except socket.timeout:
                    pass
            try:
                sim.wait(timeout=2)
            except subprocess.TimeoutExpired:
                sim.kill()
                sim.wait()
            summary['exit_code']=sim.returncode
            (out/'sitl_status.json').write_text(json.dumps(summary,indent=2))
    summary['differences'] = _verify(out,cfg)
    return summary
