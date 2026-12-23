"""@file delivery.py
@brief Сверка выдач VO, байтов UART и журнала VISO. Вызывает analysis.py.
"""
from collections import Counter
import csv
import struct
import numpy as np


def signature(dt, angles, position, confidence):
    """@brief Сигнатура сообщения без часов, отсутствующих в VISO.
    @param dt Длительность в мкс. @param angles Повороты. @param position Перемещения.
    @param confidence Качество. @return Длительность и семь float32 в порядке полей.
    """
    return struct.pack('<Q7f',dt,*angles,*position,confidence)


def compare(out, received):
    """@brief Сопоставить по содержимому и порядку без выбора ближайшего по времени пакета.
    @param out Каталог записи. @param received Пары времени видео и сигнатуры VISO.
    @return Счётчики доставки и задержка от экспозиции в часах симуляции.
    """
    from pymavlink.dialects.v20 import ardupilotmega as mav
    from bridge import ZERO
    with (out/'delta.csv').open() as f:
        queued = [r for r in csv.DictReader(f) if r['sent']=='1']
    parser = mav.MAVLink(None)
    wire = []
    for p in parser.parse_buffer((out/'vo_wire.bin').read_bytes()) or []:
        if p.get_type()=='VISION_POSITION_DELTA':
            wire.append((int(p.time_usec)-int(ZERO*1e6),
                         signature(p.time_delta_usec,p.angle_delta,p.position_delta,p.confidence)))
    available = Counter(k for _,k in wire)
    counts = Counter(k for _,k in received)
    index = {k:i for i,(_,k) in enumerate(received)}
    unique = {k:i for k,i in index.items() if available[k]==counts[k]==1}
    sent = [round(float(r['t'])*1e6) for r in queued]
    times = [us for us,_ in wire]
    last, late, delays = -1, 0, []
    with (out/'delivery.csv').open('w',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['exposure_us','packet','viso_index','viso_t','delay_ms','status'])
        for i,(us,k) in enumerate(wire):
            if k not in unique:
                writer.writerow([us,i,'','','','ambiguous' if counts[k] else 'missing'])
                continue
            j = unique[k]
            late += int(j<=last)
            last = max(j,last)
            t = received[j][0]
            delays.append((t-us*1e-6)*1000)
            writer.writerow([us,i,j,t,delays[-1],'ok'])
    return dict(queued=len(sent),wire=len(wire),viso=len(received),queue_matches=sent==times,
                matched=len(delays),out_of_order=late,ambiguous=len(wire)-len(delays)-sum(
                    not counts[k] for _,k in wire),p95_ms=float(np.percentile(delays,95)) if delays else None)
