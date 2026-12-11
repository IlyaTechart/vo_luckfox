#!/usr/bin/env python3
"""@file inertial_segments.py
@brief Построить карту GPS–VO и графики углов для трёх участков или всего полёта 003.
Запуск: tools/webui/.venv/bin/python tools/inertial_segments.py [--whole | --delta-error] исходный.html каталог_полёта каталог_вывода
"""
import argparse
import csv
import html
import json
import re
from pathlib import Path

import numpy as np
from pymavlink import DFReader

from track_compare import write_report
from webui.flight_timing import interpolate, measurement_time

SEGMENTS = [(208.0, 262.3), (262.3, 321.5), (321.5, 374.5)]  ##< интервалы времени видео


def stamp(seconds):
    """@brief Время видео в десятых долях секунды. @param seconds Секунды. @return Строка."""
    minutes, ds = divmod(round(seconds * 10), 600)
    return f'{minutes}:{ds // 10:02d},{ds % 10}'


def read_attitude(flight):
    """@brief Привязать ATT к времени видео по парам IMU из того же DataFlash.
    @param flight Каталог записи. @return Время видео и углы корпуса в градусах.
    """
    folder = flight / 'flight_controller'
    with (folder / 'imu.csv').open() as src:
        sync = np.array([(int(r['fc_time_us']), float(r['video_s'])) for r in csv.DictReader(src)])
    files = list(folder.glob('*.BIN'))
    if len(files) != 1 or np.any(np.diff(sync, axis=0) <= 0):
        raise ValueError('Проверьте соответствие журнала контроллера и времени видео')
    log = DFReader.DFReader_binary(str(files[0]))
    rows = []
    while (m := log.recv_match(type='ATT')) is not None:
        if sync[0, 0] <= m.TimeUS <= sync[-1, 0]:
            rows.append((m.TimeUS, m.Roll, m.Pitch, m.Yaw))
    att = np.asarray(rows)
    if not len(att) or np.any(np.diff(att[:, 0]) <= 0):
        raise ValueError('Нет упорядоченных измерений ATT')
    return np.interp(att[:, 0], sync[:, 0], sync[:, 1]), att[:, 1:]


def segment(source, att_t, att, start, end):
    """@brief Совместить два трека только по старту и начальному направлению.
    @param source Ряды исходного отчёта. @param att_t Время видео для ATT.
    @param att Углы корпуса. @param start Начало. @param end Конец. @return Ряды и параметры совмещения.
    """
    clock, video = np.asarray(source['t']), np.asarray(source['video'])
    if not video[0] <= start < end <= video[-1] or np.any(np.diff(video) <= 0):
        raise ValueError('Интервал не покрыт монотонным временем видео')
    grid = np.r_[start, video[(start < video) & (video < end)], end]
    times = np.interp(grid, video, clock)
    gps_t = np.interp(source['gt'], clock, video)
    gps_full = np.asarray(source['gx']) + 1j * np.asarray(source['gy'])
    vo_full = np.asarray(source['rx']) + 1j * np.asarray(source['ry'])
    gps = np.interp(grid, gps_t, gps_full)
    vo = np.interp(times, clock, vo_full)
    gps -= gps[0]
    vo -= vo[0]
    candidates = np.flatnonzero((grid >= start + 1) & (abs(gps) >= 5) & (abs(vo) >= 5))
    if not candidates.size:
        raise ValueError('Мало движения для определения начального курса')
    i = candidates[0]
    angle = np.angle(gps[i] / vo[i])
    vo *= np.exp(1j * angle)
    # Учитываем все изломы GPS между экспозициями при интегрировании ошибки.
    keep = (gps_t > start) & (gps_t < end)
    gt = np.r_[start, gps_t[keep], end]
    gz = np.interp(gt, gps_t, gps_full) - np.interp(gt[0], gps_t, gps_full)
    gps_distance = np.r_[0, np.cumsum(abs(np.diff(gz)))]
    knots = np.union1d(grid, gt)
    e = np.interp(knots, grid, vo) - np.interp(knots, gt, gz)
    integral = np.sum(np.diff(knots) * (abs(e[:-1])**2 + abs(e[1:])**2
                                         + (e[:-1].conj()*e[1:]).real) / 3)
    mode_indices = np.searchsorted(clock, times, side='right') - 1
    # Курс корпуса разворачиваем до интерполяции, чтобы переход через север не создавал скачка.
    left = np.searchsorted(att_t, start, side='right') - 1
    right = np.searchsorted(att_t, end, side='left')
    if left < 0 or right >= len(att_t) or max(np.diff(att_t[left:right+1])) > .25:
        raise ValueError('Пропуск измерений ATT на участке')
    angles = [np.interp(grid, att_t, np.degrees(np.unwrap(np.radians(v)))) for v in att.T]
    angles[2] -= 360 * np.floor(angles[2][0] / 360)

    def values(a):
        """@brief Округлить числа при экспорте. @param a Ряд. @return Список для JSON."""
        return np.round(a, 6).tolist()

    def distance(key):
        """@brief Взять накопленный путь относительно старта. @param key Колонка. @return Путь."""
        a = np.interp(times, clock, source[key])
        return values(a - a[0])

    return dict(t=values(grid), video=values(grid), gt=values(gt), gx=values(gz.real), gy=values(gz.imag),
                gps_info=['', *np.array(source['gps_info'])[keep].tolist(), ''],
                px=values(gps.real), py=values(gps.imag), rx=values(vo.real), ry=values(vo.imag),
                err1=values(abs(vo-gps)), rmse=float(np.sqrt(integral/(end-start))),
                gdist=values(np.interp(grid, gt, gps_distance)), vdist=distance('vdist'),
                mode=[source['mode'][j] for j in mode_indices],
                attitude=[values(v) for v in angles], delta=[[None, *values(np.diff(v))] for v in angles],
                alignment=dict(until=float(grid[i]), angle=float(np.degrees(angle))))


def full_attitude(flight, times):
    """@brief Привязать углы MAVLink к общей шкале бортового отчёта.
    @param flight Каталог записи. @param times Время от начала записи.
    @return Крен, тангаж и компасный курс в градусах, None при разрыве телеметрии.
    """
    with (flight / 'frames.csv').open() as src:
        origin = float(next(csv.DictReader(src))['t'])
    samples = []
    with (flight / 'mav.csv').open() as src:
        for row in csv.DictReader(src):
            if row['msg'] == 'ATT':
                t = measurement_time(row)
                if t is not None:
                    angles = [float(row[k]) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')]
                    samples.append((t, int(row['sync_epoch']), angles))
    samples.sort()
    attitude = []
    for t in times:
        angles = interpolate(samples, origin + t, .25, angular=True)
        if angles is None:
            attitude.append([None] * 3)
        else:
            roll, pitch, yaw = angles
            attitude.append([round(roll, 3), round(pitch, 3), round(yaw, 3) % 360])
    return list(zip(*attitude))


def gps_step_error(source):
    """@brief Сравнить горизонтальные перемещения за каждую полную пару отсчётов GPS.
    @param source Исходный отчёт с координатами восток/север в метрах и временем.
    @return Время видео на границах шагов, длительности, длины перемещений и нормы ошибок.
    """
    t = np.asarray(source['t'])
    gt = np.asarray(source['gt'])
    keep = (gt >= t[0]) & (gt <= t[-1])
    gt = gt[keep]
    if len(gt) < 2 or np.any(np.diff(gt) <= 0) or np.any(np.diff(t) <= 0):
        raise ValueError('Для сравнения шагов нужны упорядоченные метки GPS и VO')

    # Оба вектора берём на одних границах, в системе координат исходной карты.
    gps = np.asarray(source['gx'])[keep] + 1j * np.asarray(source['gy'])[keep]
    vo = np.interp(gt, t, np.asarray(source['rx']) + 1j * np.asarray(source['ry']))
    dg, dv = np.diff(gps), np.diff(vo)
    return dict(video=np.interp(gt, t, source['video']).tolist(), dt=np.diff(gt).tolist(),
                gps=abs(dg).tolist(), vo=abs(dv).tolist(), error=abs(dv - dg).tolist())


def main():
    """@brief Сохранить автономный отчёт для выбранных интервалов."""
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--whole', action='store_true', help='Весь исходный трек с углами и позиционной ошибкой')
    modes.add_argument('--delta-error', action='store_true',
                        help='Показать изменение расстояния GPS–VO за шаг на обоих графиках')
    for name in ('report', 'flight', 'out'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    report = args.report.read_text(encoding='utf-8')
    title_match = re.search(r'<title>(.*?) · Сравнение GPS и VO</title>', report, re.DOTALL)
    if not title_match:
        raise ValueError('Не найден заголовок исходного отчёта GPS и VO')
    title = html.unescape(title_match[1])
    if title.split(' · ', 1)[0] != args.flight.name:
        raise ValueError('Исходный отчёт и каталог телеметрии принадлежат разным полётам')
    source = json.JSONDecoder().raw_decode(report.split('const D = ', 1)[1])[0]
    args.out.mkdir(parents=True, exist_ok=True)
    if args.whole:
        source['gpsSteps'] = gps_step_error(source)
        source['attitude'] = full_attitude(args.flight, source['t'])
        write_report(args.out/'index.html', title,
                     'Весь общий интервал исходных треков GPS и VO. Углы корпуса взяты из MAVLink ATTITUDE по времени измерения.',
                     source)
        return
    att_t, att = read_attitude(args.flight)
    names = ['index.html', 'part2.html', 'part3.html']
    for idx, (start, end) in enumerate(SEGMENTS):
        data = segment(source, att_t, att, start, end)
        if args.delta_error:
            data['deltaError'] = [None, *np.diff(data['err1']).round(6).tolist()]
        alignment = data['alignment']
        links = []
        for j, (a,b) in enumerate(SEGMENTS):
            label = stamp(a) + '–' + stamp(b)
            links.append(f'<strong>{label}</strong>' if j == idx else f'<a href="{names[j]}">{label}</a>')
        direction = 'против часовой стрелки' if alignment['angle'] >= 0 else 'по часовой стрелке'
        note = (f'Оба трека начинаются в (0, 0). Направление движения измерено от {stamp(start)} '
                f'до {stamp(alignment["until"])} по видео (минимум 1 с и 5 м смещения у обоих). '
                f'Весь VO повёрнут на {abs(alignment["angle"]):.2f}° {direction}. Масштаб равен 1.')
        write_report(args.out/names[idx], title, note, data,
                     '<nav aria-label="Участки">' + '　'.join(links) + '</nav>')
        print(stamp(start), stamp(end), alignment, *(round(x, 2) for x in
              [data['gdist'][-1], data['vdist'][-1], data['rmse'], data['err1'][-1]]))


if __name__ == '__main__':
    main()
