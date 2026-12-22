"""@file grf500_test.py
@brief Проверка GRF-500 через псевдопорт и настоящий клиент VO. Запуск ctest -R grf500.
"""
import binascii
import csv
import math
import os
import pathlib
import pty
import select
import struct
import subprocess
import sys
import tempfile
import time


def packet(reg, data=b'', write=False):
    """@brief Собрать ответ независимо от драйвера.
    @param reg Команда. @param data Данные. @param write Признак записи. @return Пакет.
    """
    buf=struct.pack('<BHB',170,((len(data)+1)<<6)|write,reg)+data
    return buf+struct.pack('<H',binascii.crc_hqx(buf,0))


def expect(fd, msg):
    """@brief Проверить команду. @param fd PTY. @param msg Эталон. @return Нет."""
    buf=b''
    while len(buf)<len(msg):
        assert select.select([fd],[],[],3)[0], msg
        buf+=os.read(fd,len(msg)-len(buf))
    assert buf==msg,(buf,msg)


def targets(*values):
    """@brief Сформировать до пяти целей. @param values Миллиметры. @return Пакет 45."""
    data=b''.join(struct.pack('<ii',*(v if isinstance(v,tuple) else (v,76))) for v in values)
    return packet(45,data.ljust(40,b'\0')+struct.pack('<i',3750))


def state(proc, count, want):
    """@brief Проверить высоту в клиенте VO. @param proc Процесс приёмника.
    @param count Число отсчётов. @param want Метры либо NaN. @return Нет.
    """
    deadline=time.monotonic()+1
    while time.monotonic()<deadline:
        proc.stdin.write(b'?')
        proc.stdin.flush()
        assert select.select([proc.stdout],[],[],1)[0]
        n,v=proc.stdout.readline().split()
        if int(n)==count and (float(v)==want or math.isnan(float(v)) and math.isnan(want)):
            return
        time.sleep(.01)
    raise AssertionError((n,v,count,want))


with tempfile.TemporaryDirectory() as tmp:
    master,slave=pty.openpty()
    path=pathlib.Path(tmp)/'range.csv'
    args=[sys.argv[1],os.ttyname(slave),'@vo.grf.'+str(os.getpid()),str(path)]
    old=struct.pack('<I',5)
    mode=struct.pack('<I',6)
    with subprocess.Popen(args,env=dict(os.environ,VO_RANGE_SENSOR='grf500'),
                          stdin=subprocess.PIPE,stdout=subprocess.PIPE) as proc:
        try:
            expect(master,packet(0))
            os.write(master,packet(0,b'GRF250'.ljust(16,b'\0')))
            # Чужому устройству не должна уходить команда записи.
            expect(master,packet(0))
            # После включения первый запрос может не получить ответа.
            start=time.monotonic()
            expect(master,packet(0))
            assert time.monotonic()-start<.55
            os.write(master,packet(0,b'GRF500'.ljust(16,b'\0')))
            expect(master,packet(30))
            os.write(master,packet(30,old))
            expect(master,packet(30,mode,True))
            data=targets((700,56),(2700,78))
            bad=data[:-1]+bytes([data[-1]^1])
            os.write(master,data+packet(30,mode)+b'\xaa\xff\xff'+bad+targets(97100)*2)
            state(proc,2,math.nan)
            time.sleep(1.25)
            # Последнее ложное эхо в прогреве не должно мешать захвату 2,7 м.
            os.write(master,targets(97100))
            state(proc,3,math.nan)
            time.sleep(.85)
            os.write(master,data[:8])
            time.sleep(.02)
            os.write(master,data[8:])
            state(proc,4,math.nan)
            time.sleep(.04)
            os.write(master,targets((3200,81),(2700,78)))
            state(proc,5,2.7)
            # Пара эхо из записи 021, которая давала ложный ноль 94,534 м.
            os.write(master,targets((2800,80),(97100,32))+targets((2800,80),(88800,31)))
            state(proc,7,2.8)
            os.write(master,targets((97100,80))+targets((2800,-1))+targets((2800,30)))
            state(proc,10,math.nan)
            os.write(master,targets(-10,0,100,500001)+targets((100,80),(2800,55)))
            state(proc,12,math.nan)
            time.sleep(1.55)
            os.write(master,targets(200,500000,0))
            state(proc,13,math.nan)
            time.sleep(1.55)
            os.write(master,targets(500000))
            state(proc,14,math.nan)
            time.sleep(.04)
            os.write(master,targets(500000))
            state(proc,15,500.)
            # При тишине история теряет актуальность, служба восстанавливает режим и открывает порт.
            expect(master,packet(30,old,True))
            expect(master,packet(0))
            state(proc,0,math.nan)
        finally:
            proc.stdin.close()
            proc.wait(timeout=4)
            os.close(master)
            os.close(slave)
    assert proc.returncode==0
    with path.open() as f:
        rows=list(csv.DictReader(f))
    assert {'wrong_model','timeout','checksum','no_value'} <= {r['result'] for r in rows}
    assert [int(r['mm']) for r in rows if r['result']=='warmup']==[-1]*3
    assert [int(r['mm']) for r in rows if r['result']=='ok']==[2700,2700,2800,2800,200,500000,500000]
