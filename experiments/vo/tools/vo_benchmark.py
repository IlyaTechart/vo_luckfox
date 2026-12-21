#!/usr/bin/env python3
"""@file vo_benchmark.py
@brief Эталонный бенчмарк точности VO на декабрьских записях (ПК и плата RV1106).

Исходные папки video/flights доступны только для чтения.
Разбивает активный полёт на 6 последовательных участков по времени. На каждом участке совмещает
VO и GPS только в начальной точке и по начальному курсу (масштаб = 1.0, без подгонки по участку).

Примеры запуска из корня проекта:
  tools/webui/.venv/bin/python tools/vo_benchmark.py --where pc --tag baseline_pc
  tools/webui/.venv/bin/python tools/vo_benchmark.py --where board --segment S5 --tag board_check_s5
  tools/webui/.venv/bin/python tools/vo_benchmark.py --where pc --segment S2 --set phase-width 128
"""
import os
import argparse
import fcntl
import re
from bisect import bisect_left
import csv
import json
import math
import shlex
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]  ##< Корень репозитория vo_luckfox.
sys.path.insert(0, str(ROOT / 'tools'))
from track_compare import read_flight  # noqa: E402
from webui.flight_timing import interpolate, log_rows, measurement_time, recorded_frames  # noqa: E402

DEFAULT_FLIGHT = (ROOT / 'video/flights/2026-12-10_17-16-13__003_0101_1200').resolve()  ##< Эталонный полный полёт.
DECEMBER16_FLIGHT = (ROOT / 'video/flights/2026-12-16_16-37-45__023_0101_1200').resolve()  ##< Запись с бортовым SCALED_IMU.
DECEMBER4_FLIGHT = (ROOT / 'video/flights/2026-12-04_15-59-01__003_0101_1201').resolve()  ##< Запись со шкалой времени от первой экспозиции.
DECEMBER3_FLIGHTS = {
    '022': (ROOT / 'video/flights/2026-12-03_15-41-11__022_0101_1200').resolve(),
    '023': (ROOT / 'video/flights/2026-12-03_15-58-48__023_0101_1200').resolve(),
}  ##< Полёты с привязанными журналами ArduPilot 52 и 53 вне папки видео.
CAPTURE_CLOCK_FLIGHTS = (DECEMBER4_FLIGHT, *DECEMBER3_FLIGHTS.values())  ##< Шкала от первой экспозиции.
WORK_ROOT = ROOT / 'desktop/logs/goal_3pct'  ##< Папка кэша и результатов экспериментов (вне папки полёта).
TARGET_PCT = 3.0  ##< Целевой порог ошибки положения (% от пути GPS).

## 6 последовательных участков активного полёта 003 (от взлёта 3:28 до снижения перед посадкой 10:38).
SEGMENTS = {
    'S1': (208.0, 280.0, 'Взлёт, набор высоты и ранняя прямая (сбросы 4:07)'),
    'S2': (280.0, 352.0, 'Прямая и вход в дугу (боковой уход 4:41–5:41)'),
    'S3': (352.0, 424.0, 'Выход из дуги 5:18–6:17 и крейсерский режим'),
    'S4': (424.0, 496.0, 'Крейсерский участок на высоте 33–38 м'),
    'S5': (496.0, 568.0, 'Манёвры и разрыв кадров 8:43,1'),
    'S6': (568.0, 638.0, 'Возвратная прямая 9:50–10:30 и снижение'),
}


def stamp(seconds):
    """@brief Форматировать секунды видео в M:SS,d. @param seconds Время, с. @return Строка."""
    minutes, ds = divmod(round(float(seconds) * 10), 600)
    return f'{minutes}:{ds // 10:02d},{ds % 10}'


def board_rotation(board, tr, origin):
    """@brief Восстановить базовый поворот осей отчёта полёта (без подгонки масштаба).
    @param board Словарь D из track_compare.html.
    @param tr Бортовой track.csv.
    @param origin Начальная метка времени первой экспозиции frames.csv.
    @return Комплексный единичный множитель поворота.
    """
    idx = np.searchsorted(tr['t'], origin + board['t'][0] - 0.00051)
    sl = slice(idx, idx + len(board['t']))
    z = tr['x'][sl] + 1j * tr['y'][sl]
    z -= z[0]
    ref = np.asarray(board['rx']) + 1j * np.asarray(board['ry'])
    return np.exp(1j * np.angle(np.vdot(z, ref)))


def ensure_flight_cache(flight):
    """@brief Подготовить неизменяемый кэш meta.txt, laser.txt и шкалы времени вне папки полёта.
    @param flight Путь к каталогу полёта (только чтение).
    @return Путь к каталогу кэша и словарь метаданных шкалы.
    """
    flight = flight.resolve()
    cache_dir = WORK_ROOT / '_cache' / flight.name
    if cache_dir.is_relative_to(flight):
        raise RuntimeError('Запрещено записывать файлы внутрь папки исходного полёта')
    meta_path = cache_dir / 'meta.txt'
    laser_path = cache_dir / 'laser.txt'
    info_path = cache_dir / 'timeline.json'
    if meta_path.exists() and laser_path.exists() and info_path.exists():
        return cache_dir, json.loads(info_path.read_text(encoding='utf-8'))

    cache_dir.mkdir(parents=True, exist_ok=True)
    frames = list(log_rows(flight / 'frames.csv'))
    origin = float(frames[0]['t'])
    captures = recorded_frames(flight, frames, index_tail=True)
    heights = {r['frame']: r['frame_fc_m'] for r in log_rows(flight / 'track.csv')}
    cfg = dict(
        line.split('#')[0].split()[:2]
        for line in (flight / 'vo.cfg').read_text(encoding='utf-8').splitlines()
        if len(line.split('#')[0].split()) >= 2
    )
    offset = float(cfg.get('-track-h0', '0.3'))

    sensors = {'ATT': [], 'POS': []}
    for row in log_rows(flight / 'mav.csv'):
        kind, t = row['msg'], measurement_time(row)
        if t is not None and kind in sensors:
            keys = ('roll_deg', 'pitch_deg', 'yaw_deg') if kind == 'ATT' else ('alt_rel_m',)
            sensors[kind].append((t, int(row['sync_epoch']), [float(row[k]) for k in keys]))
    for samples in sensors.values():
        samples.sort()
    epochs = sorted({p[1] for p in sensors['ATT']})
    default_epoch = epochs[0] if epochs else 1

    board = json.JSONDecoder().raw_decode(
        (flight / 'track_compare.html').read_text(encoding='utf-8').split('const D = ', 1)[1]
    )[0]
    tr, tr_origin, _ = read_flight(flight)
    rot = board_rotation(board, tr, tr_origin)

    capture_times = []
    with meta_path.open('w', encoding='utf-8') as f:
        for i, r in enumerate(captures):
            t = int(r['capture_ns']) * 1e-9
            capture_times.append(t)
            if 'sync_valid' in r:
                angles = [float(r[k] or 'nan') for k in ('roll_deg', 'pitch_deg', 'yaw_deg')]
                sync = r['sync_valid'] == '1'
                age = float(r['mav_age_ms'] or 'nan') - float(r['ms_vo'])
                valid = math.isfinite(angles[0]) and (sync or 0 <= age < 200)
                tilt_t = t if sync else float(r['att_receive_t'])
                epoch = int(r['sync_epoch'])
            else:
                angles = interpolate(sensors['ATT'], t, 0.2, angular=True)
                valid = angles is not None
                angles = angles or [math.nan] * 3
                epoch, tilt_t = default_epoch, t
            height = heights.get(r['frame'])
            if height is None:
                pos = interpolate(sensors['POS'], t, 0.5)
                height = max(0.1, pos[0] + offset) if pos else math.nan
            print(i, r['frame'], f'{t:.9f}', int(valid), *angles, height, epoch, tilt_t, file=f)

    with laser_path.open('w', encoding='utf-8') as f:
        for r in log_rows(flight / 'range.csv'):
            if r['result'] in ('ok', 'no_value') and r['ipc_sent'] == '1':
                print(f"{int(r['mono_ns']) * 1e-9:.9f}", r['mm'], r['session'], r['seq'], file=f)

    board_t = np.asarray(board['t'])
    board_video = np.asarray(board['video'])
    cap_rel = np.asarray(capture_times) - origin
    cap_video = np.interp(cap_rel, board_t, board_video,
                          left=board_video[0] + (cap_rel[0] - board_t[0]),
                          right=board_video[-1] + (cap_rel[-1] - board_t[-1]))

    info = {
        'flight': flight.name,
        'origin_t': origin,
        'captures': len(captures),
        'rot_real': float(rot.real),
        'rot_imag': float(rot.imag),
        'rot_deg': float(np.degrees(np.angle(rot))),
        'capture_video_s': np.round(cap_video, 6).tolist(),
    }
    info_path.write_text(json.dumps(info, ensure_ascii=False, indent=2), encoding='utf-8')
    return cache_dir, info


def december4_schedule(flight, info):
    """@brief Восстановить шкалу и шесть участков движения по времени экспозиций.
    @param flight Каталог полёта с индексом исходного видео.
    @param info Сведения об экспозициях из кэша повтора.
    @return Обновлённая шкала кадров и интервалы движения.
    """
    ns = np.array([int(r['capture_ns']) for r in log_rows(flight / 'video_index.csv')])
    if len(ns) != info['captures'] or not len(ns) or np.any(np.diff(ns) <= 0):
        raise ValueError('Нарушена последовательность экспозиций в video_index.csv')
    # Старый HTML содержит лишь общую часть треков. Гироскопу нужна вся шкала.
    origin = ns[0] * 1e-9
    times = (ns - ns[0]) * 1e-9
    motion = [float(r['t']) - origin for r in log_rows(flight / 'mav.csv')
              if r['msg'] == 'HUD' and float(r['groundspeed']) >= 1.0]
    if len(motion) < 2 or not 0 <= motion[0] < motion[-1] <= times[-1]:
        raise ValueError('Невозможно определить интервал движения по HUD')
    cuts = np.linspace(motion[0], motion[-1], 7)
    segments = {f'S{i+1}': (a, b, 'Равные интервалы движения по HUD')
                for i, (a, b) in enumerate(zip(cuts, cuts[1:]))}
    return dict(info, origin_t=origin, capture_video_s=times.tolist(),
                rot_real=1.0, rot_imag=0.0), segments


def december4_reference(flight, info):
    """@brief Загрузить 3D-фиксации для оценки готовой траектории от первой экспозиции.
    @param flight Каталог записи.
    @param info Шкала времени от первой экспозиции.
    @return Координаты в метрах и время на шкале исходного видео.
    """
    from webui.flight_gps import board_gps_points
    gt, lat, lon, _ = np.array(list(board_gps_points(flight / 'gps_track.csv'))).T
    gx = np.deg2rad(lon - lon[0]) * 6378137 * math.cos(math.radians(lat[0]))
    gy = np.deg2rad(lat - lat[0]) * 6378137
    times = info['capture_video_s']
    return dict(gt=gt - info['origin_t'], gx=gx, gy=gy, t=times, video=times)


def ordinal_range_for_segments(info, segment_keys, warmup_s=3.0, pad_end_s=0.5, segments=SEGMENTS):
    """@brief Найти диапазон индексов видео [start_ord, end_ord] с прогревом опоры перед началом участка.
    @param info Словарь timeline.json.
    @param segment_keys Список имён участков ('S1'..'S6') или ['all'].
    @param segments Границы участков выбранного полёта.
    @param warmup_s Запас времени до начала участка для стабилизации опоры и фильтра наклона, с.
    @param pad_end_s Запас после конца участка для закрытия буфера MetricTrack, с.
    @return Пара (start_ord, end_ord).
    """
    n = info['captures']
    if 'all' in segment_keys:
        return 0, n - 1
    v = np.asarray(info['capture_video_s'])
    t_min = min(segments[k][0] for k in segment_keys) - warmup_s
    t_max = max(segments[k][1] for k in segment_keys) + pad_end_s
    start_ord = max(0, int(np.searchsorted(v, t_min, side='left')))
    end_ord = min(n - 1, int(np.searchsorted(v, t_max, side='right')))
    return start_ord, end_ord


def december16_schedule():
    """@brief Разделить интервал 023 с 3:00 до последней общей точки.
    @return Шесть зафиксированных до испытания интервалов в секундах видео.
    """
    cuts = np.linspace(180., 754.288, 7)
    return {f'S{i+1}': (a, b, 'Равные интервалы записи 023 с 3:00')
            for i, (a, b) in enumerate(zip(cuts, cuts[1:]))}


def prepare_scaled_gyro(flight, out_dir, times):
    """@brief Восстановить окно SCALED_IMU по времени контроллера для каждой экспозиции.
    @param flight Каталог с бортовым imu.csv и привязками TIMESYNC в frames.csv.
    @param out_dir Каталог прогона.
    @param times Шкала видео для проверки числа кадров.
    @return Файл с угловыми скоростями Y и Z либо None при пустом журнале.
    """
    frames = {r['frame']: r for r in log_rows(flight / 'frames.csv')}
    samples = {}
    for r in log_rows(flight / 'imu.csv'):
        epoch = int(r['epoch'])
        sample = (int(r['boot_ms']), float(r['receive_s']), float(r['gy_rad_s']), float(r['gz_rad_s']))
        if not all(map(math.isfinite, sample)):
            raise ValueError('Некорректное измерение SCALED_IMU')
        samples.setdefault(epoch, []).append(sample)
    if not samples:
        return None
    for values in samples.values():
        values.sort()
    path = out_dir / 'gyro.txt'
    previous = None
    with path.open('w', encoding='ascii') as stream:
        count = 0
        for i, item in enumerate(log_rows(flight / 'video_index.csv')):
            row = frames.get(item['frame'])
            window = []
            boot = float(row['fc_boot_s']) if row and row['sync_valid'] == '1' else 0.
            if math.isfinite(boot) and boot > .1:
                seq = samples.get(int(row['sync_epoch']), [])
                # Доступность последнего пакета оцениваем по записанному возрасту результата.
                limit = int(item['capture_ns'])*1e-9 + float(row['result_age_ms'])*.001
                begin = int(1000*max(boot-.2, min(previous or boot, boot-.08)))
                last = int(boot*1000)
                # Как в fc_imu_window, идём до левой опоры и отбрасываем неполные окна.
                for j in range(bisect_left(seq, (last+1,))-1, -1, -1):
                    ms, receive, y, z = seq[j]
                    if receive > limit:
                        continue
                    if len(window) == 32 or last-ms > 100:
                        window.clear()
                        break
                    window.append((ms*.001, y, z))
                    last = ms
                    if ms <= begin:
                        break
                if last > begin:
                    window.clear()
                window.reverse()
                previous = boot
            else:
                previous, boot = None, 0.
            print(i, boot, len(window), *(v for sample in window for v in sample), file=stream)
            count += 1
    if count != len(times):
        raise ValueError('Нарушена шкала экспозиций SCALED_IMU')
    return path


def prepare_gyro(flight, out_dir, times):
    """@brief Сохранить сырые отсчёты IMU0 до каждой экспозиции без расчёта курса.
    @param flight Каталог исходной записи.
    @param out_dir Каталог отдельного прогона.
    @param times Время экспозиций на шкале видео, с.
    @return Путь к потоку гироскопа либо None для старых полётов.
    """
    if flight.resolve() in DECEMBER3_FLIGHTS.values():
        # Журналы 52 и 53 привязаны к конкретным записям под полными именами.
        source = ROOT / 'desktop/logs/fc_20261203' / flight.name / 'flight_controller/imu.csv'
        if not source.is_file():
            raise FileNotFoundError(f'Отсутствует привязанный IMU0 для повтора {source}')
    else:
        source = flight / 'flight_controller/imu.csv'
    if not source.exists():
        if (flight / 'imu.csv').is_file() and (flight / 'video_index.csv').is_file():
            return prepare_scaled_gyro(flight, out_dir, times)
        return None
    with source.open(encoding='utf-8-sig') as stream:
        fields = next(csv.reader(stream), [])
    columns = ['video_s', 'imu_instance', 'gyro_y_rad_s', 'gyro_z_rad_s', 'gyro_healthy']
    if not all(col in fields for col in columns):
        raise ValueError(f'Неизвестный формат IMU0 в {source}')
    samples = np.loadtxt(source, delimiter=',', skiprows=1, ndmin=2,
                         usecols=[fields.index(col) for col in columns])
    samples = samples[(samples[:, 1] == 0) & (samples[:, 4] == 1)][:, [0, 2, 3]]
    if (not len(samples) or not np.isfinite(samples).all() or
            np.any(np.diff(samples[:, 0]) <= 0) or np.any(np.diff(times) < 0)):
        raise ValueError('Нужны упорядоченные метки времени видео и IMU0')
    path = out_dir / 'gyro.txt'
    begin = 0
    with path.open('w', encoding='ascii') as stream:
        for i, end in enumerate(np.searchsorted(samples[:, 0], times, side='right')):
            # После долгой паузы на плате всё равно начинается новая привязка.
            begin = max(begin, end - 32)
            print(i, float(times[i]), end-begin, *samples[begin:end].ravel(), file=stream)
            begin = end
    return path


def run_pc_replay(flight, cache_dir, out_dir, start_ord, end_ord, overrides, gyro=None, pc_25fps=False,
                  usb128=False):
    """@brief Выполнить повтор на ПК через ffmpeg -> desktop/build/vo_replay.
    @param flight Каталог полёта (только чтение).
    @param cache_dir Каталог кэша meta.txt и laser.txt.
    @param out_dir Каталог сохранения metric.csv.
    @param start_ord Первый индекс экспозиции.
    @param end_ord Последний индекс экспозиции (включительно).
    @param overrides Список дополнительных аргументов [-ключ, значение, ...].
    @param gyro Файл отсчётов гироскопа либо None для повтора без гироскопа.
    @param pc_25fps Начинать обработку очередного изображения каждые 40 мс.
    @param usb128 Подать с диска такие же пакеты Y128 или Y12P, как по USB на плату, с тактом 25 Гц.
    @return Длительность прогона на стене, с.
    """
    binary = ROOT / 'desktop/build/vo_replay'
    if not binary.exists():
        raise FileNotFoundError(f'Не найден {binary}; выполните ./desktop/build.sh')
    vf = (
        f"select='between(n\\,{start_ord}\\,{end_ord})',extractplanes=y"
        if (start_ord > 0 or end_ord + 1 < sum(1 for _ in (cache_dir / 'meta.txt').open()))
        else 'extractplanes=y'
    )
    ff_cmd = [
        'ffmpeg', '-v', 'error', '-threads', '4',
        '-i', str(flight / 'video.mp4'),
        '-map', '0:v:0', '-vf', vf,
        '-fps_mode', 'passthrough', '-pix_fmt', 'gray',
        '-threads', '1', '-f', 'rawvideo', 'pipe:1',
    ]
    vo_cmd = [
        str(binary), str(flight / 'vo.cfg'),
        str(cache_dir / 'meta.txt'), str(cache_dir / 'laser.txt'),
        '--range', str(start_ord), str(end_ord),
        *(['--pc-25fps'] if pc_25fps else []),
        *(['--gyro', str(gyro)] if gyro else []),
        *overrides,
    ]
    if usb128:
        packets = prepare_usb128(ff_cmd, out_dir, end_ord - start_ord + 1, usb128_center(flight, overrides))
        t0 = time.monotonic()
        with packets.open('rb') as src, (out_dir / 'metric.csv').open('wb') as out_f, \
                (out_dir / 'replay.err').open('wb') as err_f:
            subprocess.run([*vo_cmd, '--usb-128'], stdin=src, stdout=out_f, stderr=err_f, check=True)
        return time.monotonic() - t0
    t0 = time.monotonic()
    with subprocess.Popen(ff_cmd, stdout=subprocess.PIPE) as dec, \
            (out_dir / 'metric.csv').open('w', encoding='utf-8') as out_f, \
            (out_dir / 'replay.err').open('w', encoding='utf-8') as err_f:
        try:
            subprocess.run(vo_cmd, stdin=dec.stdout, stdout=out_f, stderr=err_f, check=True)
        finally:
            if dec.stdout:
                dec.stdout.close()
        if dec.wait() != 0:
            raise RuntimeError('Ошибка декодирования ffmpeg на ПК')
    return time.monotonic() - t0


def send_frames_with_ack(ff_cmd, ip, port, count):
    """@brief Отделяет приём USB от вычисления на одноядерной плате.
    @param ff_cmd Команда декодера с TCP-адресом последним аргументом.
    @param ip Адрес RV1106.
    @param port Порт vo_replay.
    @param count Ожидаемое число полных кадров Y.
    """
    size = 1920 * 1080
    with socket.create_connection((ip, port), timeout=30) as conn, \
            subprocess.Popen([*ff_cmd[:-1], 'pipe:1'], stdout=subprocess.PIPE) as dec:
        try:
            for i in range(count):
                frame = dec.stdout.read(size)
                if len(frame) != size:
                    raise RuntimeError(f'Неполный кадр Y с номером {i}')
                conn.sendall(frame)
                if conn.recv(1) != b'+':
                    raise RuntimeError(f'Нет подтверждения кадра {i}')
            conn.shutdown(socket.SHUT_WR)
            if dec.stdout.read(1) or dec.wait() != 0:
                raise RuntimeError('Лишние кадры или ошибка декодера')
        finally:
            if dec.poll() is None:
                dec.kill()


def usb128_center(flight, overrides):
    """@brief Выбрать пакет с центром только для сетки 64 с включённой пирамидой.
    @param flight Каталог полёта. @param overrides Ключи повтора после настроек записи.
    @return True, если в пакет нужно включить исходные пиксели центра.
    """
    settings = {'phase-width': '64', 'phase-pyramid': '1'}
    for line in (flight / 'vo.cfg').read_text().splitlines():
        fields = line.partition('#')[0].split()
        if len(fields) == 2:
            settings[fields[0].lstrip('-')] = fields[1]
    for key, value in zip(overrides, overrides[1:]):
        if key.lstrip('-') in settings:
            settings[key.lstrip('-')] = value
    return float(settings['phase-width']) == 64 and settings['phase-pyramid'] == '1'


def prepare_usb128(ff_cmd, out_dir, count, center=False):
    """@brief Подготовить поток яркости и масок на ПК до запуска такта 25 Гц.
    @param ff_cmd Полный декодер с адресом назначения в последнем аргументе.
    @param out_dir Отдельный каталог повтора.
    @param count Ожидаемое число экспозиций.
    @param center Добавлять область 184×156 из исходного изображения.
    @return Проверенный файл пакетов Y128 или Y12P.
    """
    path = out_dir / 'frames.y128'
    packer = ROOT / 'desktop/build/vo_replay'
    with path.open('wb') as dst, subprocess.Popen([*ff_cmd[:-1], 'pipe:1'], stdout=subprocess.PIPE) as dec:
        try:
            subprocess.run([str(packer), '--pack-128-center' if center else '--pack-128'], stdin=dec.stdout, stdout=dst, check=True)
        finally:
            dec.stdout.close()
        if dec.wait():
            raise RuntimeError('Ошибка декодирования видео для Y128')
    if path.stat().st_size != count * (128 * 72 + 24 + (184 * 156 if center else 0)):
        raise ValueError('Число пакетов Y128 расходится с индексом видео')
    return path


def run_board_replay(flight, cache_dir, out_dir, start_ord, end_ord, overrides, port=9000, gyro=None,
                     frame_ack=False, usb128=False):
    """@brief Выполнить аппаратный повтор на подключённой плате RV1106 по USB (TCP 9000).
    @param flight Каталог полёта (только чтение).
    @param cache_dir Каталог кэша meta.txt и laser.txt.
    @param out_dir Каталог сохранения metric.csv.
    @param start_ord Первый индекс экспозиции.
    @param end_ord Последний индекс экспозиции (включительно).
    @param overrides Список дополнительных аргументов [-ключ, значение, ...].
    @param port TCP-порт передачи сырых кадров Y на плату.
    @param gyro Файл отсчётов гироскопа либо None для повтора без гироскопа.
    @param frame_ack Дожидаться обработки перед отправкой каждой следующей экспозиции.
    @param usb128 Передавать готовые пакеты Y128 или Y12P и выдерживать 25 Гц на плате.
    @return Кортеж (длительность с, SSH-хост платы, IP платы).
    """
    ctl = ROOT / 'scripts/board_ctl.sh'
    host = subprocess.check_output([str(ctl), 'host'], text=True).strip()
    ip = subprocess.check_output([str(ctl), 'ip'], text=True).strip()
    subprocess.run([str(ctl), 'ensure-idle'], check=True)

    ssh_opts = ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5']
    subprocess.run(['ssh', *ssh_opts, host, 'mkdir -p /userdata/bench'], check=True)
    if not (ROOT / 'build/vo_replay').exists():
        subprocess.run([str(ctl), 'deploy-replay'], check=True)
    else:
        # Всегда сверяем контрольную сумму бинарника на плате перед запуском.
        local_sha = subprocess.check_output(['sha256sum', str(ROOT / 'build/vo_replay')], text=True).split()[0]
        remote_sha = subprocess.check_output(
            ['ssh', *ssh_opts, host, 'sha256sum /userdata/bench/vo_replay 2>/dev/null || echo none'],
            text=True,
        ).split()[0]
        if local_sha != remote_sha:
            subprocess.run(['scp', *ssh_opts, str(ROOT / 'build/vo_replay'), f'{host}:/userdata/bench/vo_replay'], check=True)

    subprocess.run([
        'scp', *ssh_opts,
        str(flight / 'vo.cfg'), str(cache_dir / 'meta.txt'), str(cache_dir / 'laser.txt'),
        *([str(gyro)] if gyro else []),
        f'{host}:/userdata/bench/',
    ], check=True)

    # Бортовой VO захватывает эту же блокировку. Защищаем и промежуток
    # между проверкой свободной платы и фактическим стартом повтора.
    remote_args = ' '.join(shlex.quote(x) for x in [
        *(['env', 'VO_PHASE_PROFILE=1'] if os.getenv('VO_PHASE_PROFILE') == '1' else []),
        'flock', '-n', '/run/vo-session.lock',
        '/userdata/bench/vo_replay',
        '/userdata/bench/vo.cfg', '/userdata/bench/meta.txt', '/userdata/bench/laser.txt',
        *(['--gyro', '/userdata/bench/gyro.txt'] if gyro else []),
        '--listen', str(port),
        *(['--frame-ack'] if frame_ack else []),
        *(['--usb-128'] if usb128 else []),
        '--range', str(start_ord), str(end_ord),
        *overrides,
    ])

    vf = f"select='between(n\\,{start_ord}\\,{end_ord})',extractplanes=y"
    ff_cmd = [
        'ffmpeg', '-v', 'error', '-threads', '4',
        '-i', str(flight / 'video.mp4'),
        '-map', '0:v:0', '-vf', vf,
        '-fps_mode', 'passthrough', '-pix_fmt', 'gray',
        '-threads', '1','-frames:v',str(end_ord-start_ord+1), '-f', 'rawvideo', f'tcp://{ip}:{port}',
    ]

    packets = prepare_usb128(ff_cmd, out_dir, end_ord - start_ord + 1, usb128_center(flight, overrides)) if usb128 else None
    t0 = time.monotonic()
    with (out_dir / 'metric.csv').open('w', encoding='utf-8') as out_f, \
            (out_dir / 'replay.err').open('w', encoding='utf-8') as err_f:
        board_proc = subprocess.Popen(
            ['ssh', *ssh_opts, host, remote_args],
            stdout=out_f, stderr=err_f,
        )
        try:
            # Ждём открытия слушающего сокета на плате (до 5 с).
            ready = False
            for _ in range(50):
                if board_proc.poll() is not None:
                    raise RuntimeError('vo_replay на плате завершился до приёма кадров; см. replay.err')
                err_text = (out_dir / 'replay.err').read_text(encoding='utf-8', errors='replace')
                if f'listening on TCP port {port}' in err_text:
                    ready = True
                    break
                time.sleep(0.1)
            if not ready:
                time.sleep(0.5)
            if packets:
                # Плата задаёт темп. Небольшая очередь сглаживает задержки USB.
                with packets.open('rb') as src, socket.create_connection((ip, port), timeout=30) as conn:
                    conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 32768)
                    while block := src.read(65536):
                        conn.sendall(block)
                    conn.shutdown(socket.SHUT_WR)
            elif frame_ack:
                send_frames_with_ack(ff_cmd, ip, port, end_ord - start_ord + 1)
            else:
                subprocess.run(ff_cmd, check=True)
            if board_proc.wait(timeout=120) != 0:
                raise RuntimeError('vo_replay на плате вернул ненулевой код; см. replay.err')
        finally:
            if board_proc.poll() is None:
                board_proc.kill()
                board_proc.wait()
                subprocess.run([str(ctl), 'ensure-idle'], check=False)

    return time.monotonic() - t0, host, ip


def evaluate_segment(board, vo_t, vo_xy, vo_dist, vo_modes, vo_ms, start_v, end_v):
    """@brief Оценить точность VO на интервале времени видео [start_v, end_v].
    Правило: общий старт (0,0) и совмещение начального курса в начале участка (масштаб = 1.0).
    @param board Словарь D из track_compare.html (эталонный GPS и шкала video <-> t).
    @param vo_t Относительное время кадров VO (t - origin), с.
    @param vo_xy Комплексные координаты VO в системе карты отчёта.
    @param vo_dist Накопленная длина пути VO, м.
    @param vo_modes Массив режимов кадров (0=OK, 1=PRED, 2=LOST).
    @param vo_ms Массив времени обработки кадра, мс.
    @param start_v Начало участка по времени видео, с.
    @param end_v Конец участка по времени видео, с.
    @return Словарь метрик участка.
    """
    b_clock = np.asarray(board['t'])
    b_video = np.asarray(board['video'])
    start_c = float(np.interp(start_v, b_video, b_clock))
    end_c = float(np.interp(end_v, b_video, b_clock))
    if vo_t[0] > start_c + 0.05 or vo_t[-1] < end_c - 0.05:
        raise ValueError(f'Прогон не покрывает участок [{start_v}, {end_v}] с')

    grid_v = np.r_[start_v, b_video[(start_v < b_video) & (b_video < end_v)], end_v]
    grid_c = np.interp(grid_v, b_video, b_clock)

    gps_t = np.asarray(board['gt'])
    gps_v = np.interp(gps_t, b_clock, b_video)
    gps_full = np.asarray(board['gx']) + 1j * np.asarray(board['gy'])

    gps = np.interp(grid_v, gps_v, gps_full)
    vo = np.interp(grid_c, vo_t, vo_xy)
    gps -= gps[0]
    vo -= vo[0]

    # Единое правило начального курса: первая точка >= 1 с от старта участка, где оба трека отошли >= 5 м.
    candidates = np.flatnonzero((grid_v >= start_v + 1.0) & (np.abs(gps) >= 5.0) & (np.abs(vo) >= 5.0))
    if not candidates.size:
        raise ValueError(f'На участке [{start_v}, {end_v}] недостаточно движения (>=5 м) для привязки начального курса')
    i_align = int(candidates[0])
    align_angle = float(np.angle(gps[i_align] / vo[i_align]))
    vo_aligned = vo * np.exp(1j * align_angle)

    keep_gps = (gps_v > start_v) & (gps_v < end_v)
    gt_seg = np.r_[start_v, gps_v[keep_gps], end_v]
    gz_seg = np.interp(gt_seg, gps_v, gps_full) - np.interp(start_v, gps_v, gps_full)
    gps_dist_m = float(np.sum(np.abs(np.diff(gz_seg))))
    vo_dist_m = float(np.interp(end_c, vo_t, vo_dist) - np.interp(start_c, vo_t, vo_dist))

    knots = np.union1d(grid_v, gt_seg)
    err_vec = np.interp(knots, grid_v, vo_aligned) - np.interp(knots, gt_seg, gz_seg)
    err_abs = np.abs(err_vec)
    integral = float(np.sum(
        np.diff(knots) * (err_abs[:-1] ** 2 + err_abs[1:] ** 2 + (err_vec[:-1].conj() * err_vec[1:]).real) / 3.0
    ))
    rmse_m = math.sqrt(integral / (end_v - start_v))
    max_err_m = float(np.max(err_abs))
    end_err_m = float(err_abs[-1])

    frame_mask = (vo_t >= start_c) & (vo_t <= end_c)
    seg_modes = vo_modes[frame_mask]
    seg_ms = vo_ms[frame_mask]
    n_frames = int(len(seg_modes))
    ok_pct = 100.0 * float(np.sum(seg_modes == 0)) / max(1, n_frames)

    rmse_pct = 100.0 * rmse_m / gps_dist_m
    max_pct = 100.0 * max_err_m / gps_dist_m
    end_pct = 100.0 * end_err_m / gps_dist_m
    len_err_pct = 100.0 * (vo_dist_m - gps_dist_m) / gps_dist_m

    return {
        'span_video_s': [start_v, end_v],
        'span_label': f'{stamp(start_v)}–{stamp(end_v)}',
        'align_after_s': round(float(grid_v[i_align] - start_v), 2),
        'align_deg': round(math.degrees(align_angle), 3),
        'frames': n_frames,
        'ok_pct': round(ok_pct, 2),
        'gps_m': round(gps_dist_m, 2),
        'vo_m': round(vo_dist_m, 2),
        'len_err_pct': round(len_err_pct, 2),
        'rmse_m': round(rmse_m, 2),
        'rmse_pct': round(rmse_pct, 2),
        'max_err_m': round(max_err_m, 2),
        'max_err_pct': round(max_pct, 2),
        'end_err_m': round(end_err_m, 2),
        'end_err_pct': round(end_pct, 2),
        'ms_mean': round(float(np.mean(seg_ms)), 3) if len(seg_ms) else 0.0,
        'ms_p95': round(float(np.percentile(seg_ms, 95)), 3) if len(seg_ms) else 0.0,
        'over_40ms': int(np.count_nonzero(seg_ms > 40.0)),
        'ms_max': round(float(np.max(seg_ms)), 3) if len(seg_ms) else 0.0,
        'pass_3pct': bool(rmse_pct <= TARGET_PCT and end_pct <= TARGET_PCT),
    }


def stage_profile(path, ids):
    """@brief Сводка покадровых замеров с теми же границами, что у судьи.
    @param path Журнал stderr при VO_PHASE_PROFILE=1.
    @param ids Номера экспозиций в зачётной части.
    @return Сводка числа попыток и времени в мс либо пустой словарь.
    """
    fields = ('heading', 'spot', 'resize', 'blur', 'ortho', 'rect', 'fft', 'metric')
    samples = {}
    with path.open(encoding='utf-8', errors='replace') as stream:
        for line in stream:
            if not line.startswith('PROFILE,'):
                continue
            values = line.strip().split(',')
            if len(values) != len(fields) + 3 or int(values[1]) in samples:
                raise ValueError('Повреждённый или повторный замер PROFILE')
            samples[int(values[1])] = [float(v) for v in values[2:]]
    if not samples:
        return {}
    measurements = np.asarray([samples[i] for i in ids])
    tries, counts = np.unique(measurements[:, 0], return_counts=True)
    stages = {}
    for name, ms in zip(fields, measurements[:, 1:].T):
        stats = (np.mean(ms), *np.percentile(ms, [50, 95, 99, 100]))
        stages[name] = dict(zip(('mean', 'p50', 'p95', 'p99', 'max'), np.round(stats, 6).tolist()))
    return {'attempts': {int(k): int(v) for k, v in zip(tries, counts)}, 'ms': stages}


def format_markdown_table(summary):
    """@brief Сформировать читаемую Markdown-таблицу результатов прогона.
    @param summary Итоговый словарь прогона.
    @return Текст отчёта в формате Markdown.
    """
    lines = [
        f"## Прогон `{summary['tag']}` ({summary['where']})",
        f"- Полёт: `{summary['flight']}` | Настройки сверх `vo.cfg`: `{ ' '.join(summary['overrides']) or '(штатные)' }`",
        f"- Время прогона: `{summary['wall_sec']:.1f} с` | Обработано кадров: `{summary['processed_frames']}`",
        "",
        "| Участок | Интервал | GPS, м | VO, м | ΔДлина, % | Курс0, ° | OK, % | RMSE, м (%) | В конце, м (%) | мс (ср / p95) | <= 3% |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|:---:|",
    ]
    if summary.get('phase_study'):
        label = summary['phase_study']
        note = 'Дополнительная задержка среднего до 240 мс.' if label != 'heading' else 'Без дополнительного сглаживания.'
        lines.insert(3, f'- Исследование ФК `{label}`. {note}')
    if summary['where'].startswith('board'):
        mode = 'с подтверждением каждого кадра' if summary.get('frame_ack') else 'непрерывно'
        lines.insert(3, f'- Подача кадров по USB {mode}')
    if 'pace' in summary:
        pace = summary['pace']
        platform = 'RV1106 · USB 128×72' if summary['where'].startswith('board') else 'ПК'
        lines.insert(3, f"- {platform} · {pace['fps']:.3f} кадра/с · p95 опоздания {pace['late_p95_ms']:.3f} мс"
                        f" · после срока следующего кадра завершено {pace['missed_deadlines']}")
    for key, m in summary['segments'].items():
        status = 'PASS' if m['pass_3pct'] else 'FAIL'
        lines.append(
            f"| **{key}** | {m['span_label']} | {m['gps_m']:.1f} | {m['vo_m']:.1f} | {m['len_err_pct']:+.2f}% | "
            f"{m['align_deg']:+.2f}° | {m['ok_pct']:.1f}% | "
            f"{m['rmse_m']:.1f} (**{m['rmse_pct']:.2f}%**) | {m['end_err_m']:.1f} (**{m['end_err_pct']:.2f}%**) | "
            f"{m['ms_mean']:.2f} / {m['ms_p95']:.2f} | {status} |"
        )
    agg = summary['aggregate']
    lines.extend([
        "",
        f"**Итог по участкам:** пройдено `<= {TARGET_PCT:.1f}%`: **{agg['passed_count']}/{agg['total_segments']}** | "
        f"Худший RMSE: **{agg['worst_rmse_pct']:.2f}%** | Худший финиш участка: **{agg['worst_end_pct']:.2f}%** | "
        f"Медиана финиша: **{agg['median_end_pct']:.2f}%**",
    ])
    return '\n'.join(lines) + '\n'


def main():
    """@brief Точка входа CLI эталонного бенчмарка."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--flight', type=Path, default=DEFAULT_FLIGHT, help='Путь к эталонному полёту (только чтение)')
    ap.add_argument('--spatial-only',action='store_true',help='Совместимость со старыми командами. KLT и CCORR всегда самостоятельны')
    ap.add_argument('--legacy',action='store_true',help='На ПК сравнить с исходным KLT или CCORR')
    ap.add_argument('--mode', choices=('phase','klt','ccorr'), default=None, help='Движок повтора, по умолчанию phase')
    ap.add_argument('--where', choices=('pc', 'board'), default='pc', help='Где исполнять трекер: pc или board (RV1106)')
    ap.add_argument('--segment', default='all',
                    help='Какой участок прогнать: all или список через запятую (например, S2 или S1,S2,S5)')
    ap.add_argument('--tag', default='', help='Короткое имя прогона для папки логов')
    ap.add_argument('--frame-ack', action='store_true', help='Передавать следующий кадр по USB только после ответа платы')
    ap.add_argument('--usb-128', action='store_true', help='Вход ФК 128×72 при 25 Гц по USB на плате или локально на ПК')
    ap.add_argument('--pc-25fps', action='store_true', help='ПК, подача в ФК каждые 40 мс с исходными метками экспозиций')
    ap.add_argument('--phase-study', choices=('heading','position','both'),
                    help='Орто-ФК с гироскопом на ПК или RV1106. Поправка курса, сглаживание выхода или оба изменения')
    ap.add_argument('--port', type=int, default=9000, help='TCP-порт для --where board')
    ap.add_argument('--set', nargs=2, action='append', default=[], metavar=('KEY', 'VAL'),
                    help='Переопределить ключ vo.cfg, например --set phase-width 128. Допускается несколько ключей')
    args = ap.parse_args()

    if args.usb_128 and ((args.mode and args.mode != 'phase') or args.frame_ack or args.pc_25fps):
        ap.error('--usb-128 требует ФК без --frame-ack и --pc-25fps, такт 25 Гц уже включён')
    if args.frame_ack and args.where != 'board':
        ap.error('--frame-ack применяется только с --where board')
    if args.pc_25fps and args.where != 'pc':
        ap.error('--pc-25fps применяется только с --where pc')
    global WORK_ROOT
    if args.mode:
        WORK_ROOT = ROOT / 'desktop/logs/klt_ccorr_dev'
    else:
        args.mode = 'phase'
    if args.phase_study and args.mode != 'phase':
        ap.error('--phase-study доступен только для ФК')
    if args.spatial_only and (args.legacy or args.mode == 'phase'):
        ap.error('--spatial-only требует современного KLT или CCORR')
    flight = args.flight.resolve()
    if not (flight / 'video.mp4').exists():
        raise FileNotFoundError(f'В папке полёта не найден video.mp4: {flight}')

    cache_dir, info = ensure_flight_cache(flight)
    capture_clock = flight in CAPTURE_CLOCK_FLIGHTS
    segments = SEGMENTS
    if capture_clock:
        info, segments = december4_schedule(flight, info)

    if flight.name == DECEMBER16_FLIGHT.name:
        segments = december16_schedule()

    if args.segment == 'all':
        seg_keys = list(segments.keys())
        run_all = True
    else:
        seg_keys = [s.strip() for s in args.segment.split(',') if s.strip()]
        for k in seg_keys:
            if k not in segments:
                raise ValueError(f'Неизвестный участок {k}; допустимы: all или {", ".join(segments)}')
        run_all = False

    # В старом профиле от 4 декабря ещё нет ключей орто-ФК.
    overrides = ['-phase-ortho', '1', '-phase-undistort', '1'] if capture_clock else []
    for k, v in args.set:
        key = k if k.startswith('-') else f'-{k}'
        overrides.extend([key, v])

    start_ord, end_ord = ordinal_range_for_segments(info, ['all'] if run_all else seg_keys, segments=segments)

    if args.legacy and (args.where != 'pc' or args.mode == 'phase'):
        ap.error('--legacy поддерживает только KLT и CCORR на ПК')
    options = ['--mode', args.mode]
    if args.phase_study:
        options.extend(['--phase-study', args.phase_study])
    if args.legacy:
        options.append('--legacy')
    if args.spatial_only:
        options.append('--spatial-only')
    options.extend(overrides)
    stamp_str = time.strftime('%Y%m%d_%H%M%S')
    tag = args.tag or f"{args.mode}_{args.where}_{'all' if run_all else '-'.join(seg_keys)}_{stamp_str}"
    out_dir = WORK_ROOT / 'runs' / tag
    if not re.fullmatch(r'[a-zA-Z0-9_-]+',tag) or not out_dir.resolve().is_relative_to((WORK_ROOT / 'runs').resolve()):
        raise RuntimeError('Запрещена запись внутрь папки полёта')
    out_dir.mkdir(parents=True, exist_ok=True)
    # Дескриптор живёт до конца main. Защищаем результат от конкурирующего запуска.
    run_lock = (out_dir / '.run.lock').open('a')
    try:
        fcntl.flock(run_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        ap.error(f'Идёт другой прогон с именем {tag}')
    if (out_dir / 'summary.json').exists():
        ap.error(f'Прогон {tag} уже завершён. Задайте уникальный --tag')

    gyro = prepare_gyro(flight, out_dir, info['capture_video_s'])
    if args.phase_study and gyro is None:
        ap.error('Для проверки --phase-study нужны отсчёты гироскопа')
    board_host, board_ip = None, None
    if args.where == 'pc':
        wall_sec = run_pc_replay(flight, cache_dir, out_dir, start_ord, end_ord, options,
                                 gyro=gyro, pc_25fps=args.pc_25fps, usb128=args.usb_128)
    else:
        wall_sec, board_host, board_ip = run_board_replay(
            flight, cache_dir, out_dir, start_ord, end_ord, options, port=args.port, gyro=gyro,
            frame_ack=args.frame_ack, usb128=args.usb_128
        )

    with (out_dir / 'metric.csv').open(encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if len(rows) != end_ord - start_ord + 1:
        raise RuntimeError(f'Ожидалось {end_ord-start_ord+1} строк metric.csv, получено {len(rows)}')

    origin = info['origin_t']
    rot = complex(info['rot_real'], info['rot_imag'])
    vo_t = np.array([float(r['t']) - origin for r in rows])
    vo_raw = np.array([complex(float(r['x']), float(r['y'])) for r in rows])
    vo_xy = (vo_raw - vo_raw[0]) * rot
    vo_dist = np.array([float(r['dist']) for r in rows])
    vo_modes = np.array([int(r['mode']) for r in rows])
    vo_ms = np.array([float(r['ms']) for r in rows])

    board_data = december4_reference(flight, info) if capture_clock else json.JSONDecoder().raw_decode(
        (flight / 'track_compare.html').read_text(encoding='utf-8').split('const D = ', 1)[1]
    )[0]

    evaluated = {}
    for k in seg_keys:
        a, b, desc = segments[k]
        m = evaluate_segment(board_data, vo_t, vo_xy, vo_dist, vo_modes, vo_ms, a, b)
        m['description'] = desc
        evaluated[k] = m

    if run_all:
        full_a = segments['S1'][0]
        full_b = segments['S6'][1]
        m_full = evaluate_segment(board_data, vo_t, vo_xy, vo_dist, vo_modes, vo_ms, full_a, full_b)
        m_full['description'] = 'Весь активный полёт S1..S6 (общий старт и начальный курс на взлёте)'
        evaluated['FULL'] = m_full

    only_segs = [evaluated[k] for k in seg_keys]
    summary = {
        'tag': tag,
        'mode': args.mode, 'legacy': args.legacy, 'spatial_only': not args.legacy and args.mode != 'phase',
        'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
        'frame_ack': bool(board_host and args.frame_ack),
        'usb128': args.usb_128,
        'phase_study': args.phase_study,
        'where': args.where if not board_host else f'board ({board_host} / {board_ip})',
        'flight': flight.name,
        'ordinal_range': [start_ord, end_ord],
        'processed_frames': len(rows),
        'overrides': overrides,
        'wall_sec': round(wall_sec, 2),
        'segments': evaluated,
        'aggregate': {
            'total_segments': len(only_segs),
            'passed_count': sum(1 for m in only_segs if m['pass_3pct']),
            'worst_rmse_pct': max(m['rmse_pct'] for m in only_segs),
            'worst_end_pct': max(m['end_err_pct'] for m in only_segs),
            'median_rmse_pct': round(float(np.median([m['rmse_pct'] for m in only_segs])), 2),
            'median_end_pct': round(float(np.median([m['end_err_pct'] for m in only_segs])), 2),
            'mean_ms': round(float(np.mean(vo_ms)), 3),
            'p95_ms': round(float(np.percentile(vo_ms, 95)), 3),
            'max_ms': round(float(np.max(vo_ms)), 3),
        },
    }

    if not args.legacy:
        match = re.search(r'MEASURE pairs=(\d+) valid=(\d+) phase_pairs=(\d+)',
                          (out_dir / 'replay.err').read_text(errors='replace'))
        if not match:
            raise RuntimeError('Стенд не подтвердил запуск измерителя сдвига')
        pairs, valid, phase_pairs = map(int, match.groups())
        if args.mode != 'phase':
            if phase_pairs or not pairs or not valid:
                raise RuntimeError('Пространственный метод не подтвердил самостоятельное измерение')
            summary['spatial'] = dict(pairs=pairs, valid=valid, phase_pairs=phase_pairs)
        elif pairs or not phase_pairs:
            raise RuntimeError('Нарушено разделение измерителей ФК и пространственных методов')
        summary['phase_pairs'] = phase_pairs
    if args.pc_25fps or args.usb_128:
        # Отделяем время подачи от запуска ffmpeg и закрытия файлов.
        with (out_dir / 'replay.err').open() as stream:
            stamps = np.array([line.split()[1:] for line in stream if line.startswith('PACE ')], dtype=float)
        if (stamps.shape != (len(rows), 3) or len(rows) < 2 or
                not np.array_equal(stamps[:, 0], [int(r['frame']) for r in rows])):
            raise ValueError('Метки подачи не совпали с кадрами VO')
        plan = 40.0 * np.arange(len(rows))
        if args.usb_128:
            with (out_dir / 'replay.err').open() as stream:
                times = np.array([line.split()[1:] for line in stream if line.startswith('PHASE_MS ')], dtype=float)
            if (times.shape != (len(rows), 2) or not np.array_equal(times[:, 0], stamps[:, 0])
                    or not np.isfinite(times).all() or (times[:, 1] < 0).any()):
                raise ValueError('Нарушен порядок замеров ФК или их длительность')
            for name, values in [('phase', times[:, 1]), ('step', stamps[:, 2] - stamps[:, 1])]:
                summary[name + '_timing'] = dict(mean_ms=float(np.mean(values)),
                                                p95_ms=float(np.percentile(values, 95)),
                                                max_ms=float(np.max(values)))
        summary['pace'] = {
            'fps': (len(rows)-1)*1000.0 / (stamps[-1, 1] - stamps[0, 1]),
            'late_p95_ms': float(np.percentile(stamps[:, 1] - plan, 95)),
            'late_max_ms': float(np.max(stamps[:, 1] - plan)),
            'missed_deadlines': int(np.sum(stamps[:, 2] > plan + 40.0)),
        }

    if os.getenv('VO_PHASE_PROFILE') == '1':
        bounds = (
            min(segments[k][0] for k in seg_keys), max(segments[k][1] for k in seg_keys))
        lower, upper = np.interp(bounds, board_data['video'], board_data['t'])
        ids = [int(row['frame']) for row, t in zip(rows, vo_t) if lower <= t <= upper]
        summary['profile'] = stage_profile(out_dir / 'replay.err', ids)
    (out_dir / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding='utf-8')
    md = format_markdown_table(summary)
    (out_dir / 'report.md').write_text(md, encoding='utf-8')
    print(md)
    print(f'Артефакты прогона сохранены в: {out_dir}')


if __name__ == '__main__':
    main()
