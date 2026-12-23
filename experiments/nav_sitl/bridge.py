"""@file bridge.py
@brief Двусторонний UART внутри изолированной сети. Импортируется из run.py.
"""
import csv
import mmap
import os
import pty
import select
import struct
import subprocess
import tty
from contextlib import ExitStack
from pathlib import Path

ROOT = Path(__file__).resolve().parent  # ///< Стенд, не основной src.
ZERO = 1000.0  # ///< Время первой экспозиции на виртуальной плате, с.


def command(cache, port, begin, end, model):
    """@brief Аргументы процесса обработки одной записи.
    @param cache Каталог Y12P. @param port PTY или control. @param begin Начало.
    @param end Конец. @param model Режим высоты. @return Список аргументов.
    """
    return [ROOT/'build/vo_pc',ROOT.parent/'vo/vo.cfg',cache/'frames.y12p',port,
            str(begin),str(end),model]


def _reply(proc, expected):
    """@brief Дождаться шага без продвижения времени модели.
    @param proc Адаптер. @param expected Ожидаемый ответ.
    """
    if not select.select([proc.stdout], [], [], 6)[0] or proc.stdout.readline().strip()!=expected:
        raise RuntimeError('Адаптер VO не подтвердил экспозицию, см. vo.log')


def joint(out, cache, manifest, begin, speed, fault, gaps):
    """@brief Провести тест с обратной связью, передавая только байты реального протокола.
    @param out Каталог результата. @param cache Каталог Y12P. @param manifest Сценарий.
    @param begin Начало движения модели. @param speed Ускорение.
    @param fault Подмена GPS в симуляторе. @param gaps Временные интервалы потери VO.
    @return Сводка сеанса ArduCopter.
    """
    import sitl
    import motion
    end = manifest['end']
    state = motion.load(out, begin)
    with (out/'camera.csv').open() as f:
        rows = [(float(r['t']), int(r['frame'])) for r in csv.DictReader(f) if begin<=float(r['t'])<=end]
    if not rows:
        raise ValueError('Пустой отрезок')
    with ExitStack() as stack:
        master, slave = pty.openpty()
        for fd in (master, slave):
            stack.callback(os.close,fd)
        tty.setraw(slave)
        os.set_blocking(master,False)
        clock = stack.enter_context((out/'clock.us').open('x+b'))
        clock.write(struct.pack('=Q',round((ZERO+begin-sitl.WARMUP)*1e6)))
        clock.flush()
        shared = stack.enter_context(mmap.mmap(clock.fileno(),8))
        mapping = stack.enter_context((out/'clock.csv').open('x'))
        mapping.write('t,sim_us\n')
        log = stack.enter_context((out/'vo.log').open('xb'))
        wire = stack.enter_context((out/'vo_wire.bin').open('xb'))
        (out/"uart").mkdir()
        proc = subprocess.Popen(command(cache,os.ttyname(slave),begin,end,manifest['range_mode']),
                                cwd=out,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=log,
                                env=dict(os.environ,VO_SIM_CLOCK='1',VO_NO_LIVE='1',VO_RECORD_IMU='1',VO_ODOMETRY_EKF='1'))
        incoming, outgoing = bytearray(), bytearray()
        index=0

        def step(t,us,conn):
            """@brief Доставить байты и выдать готовые экспозиции по времени симулятора.
            @param t Время видео. @param us Время SITL. @param conn Поток MAVLink.
            """
            nonlocal index
            struct.pack_into('=Q',shared,0,round((t+ZERO)*1e6))
            if us%20000==0:
                mapping.write(f'{t:.9f},{us}\n')
            try:
                data=conn.recv(65536)
                if not data:
                    raise EOFError('SITL закрыл порт VO')
                incoming.extend(data)
            except BlockingIOError:
                pass
            if incoming:
                try:
                    del incoming[:os.write(master,incoming)]
                except BlockingIOError:
                    pass
            try:
                data=os.read(master,65536)
                if data:
                    outgoing.extend(data)
                    wire.write(data)
            except BlockingIOError:
                pass
            if outgoing:
                try:
                    del outgoing[:conn.send(outgoing)]
                except BlockingIOError:
                    pass
            if len(outgoing)+len(incoming)>65536:
                raise RuntimeError('Отставание виртуального UART')
            # Дать VO 20 мс на поступление ATTITUDE. Метка экспозиции остаётся исходной.
            while index<len(rows) and rows[index][0]+.020<=t+1e-8:
                capture,frame=rows[index]
                allow=manifest['scenario']!='gps' and not any(a<=capture<b for a,b in gaps)
                proc.stdin.write(f'{frame} {int(allow)}\n'.encode())
                proc.stdin.flush()
                _reply(proc,b'OK')
                index+=1
        try:
            _reply(proc,b'READY')
            result=sitl.run(out,manifest['origin'],state,begin,end+.10,manifest['high'],
                            manifest['profile'],speed,step,fault)
            if index!=len(rows):
                raise RuntimeError(f'Обработано {index} из {len(rows)} экспозиций')
            if proc.wait(timeout=4):
                raise RuntimeError('Ошибка выгрузки VO')
            result['frames']=index
            return result
        finally:
            proc.stdin.close()
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            proc.stdout.close()
