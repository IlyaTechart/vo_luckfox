"""@file flight_timing.py
@brief Подтверждённые кадры и исходное время телеметрии новых записей; совместимость со старыми.
"""
import csv
import math


def recorded_frames(directory, frames):
    """@brief Связать видеокадры с VO по подтверждениям кодера, без сдвига после пропуска.
    @param directory папка записи @param frames строки frames.csv @return строки в порядке видео.
    """
    path = directory / 'video_index.csv'
    if not path.exists():
        if frames and 'capture_ns' in frames[0]:
            raise ValueError('Новая запись требует video_index.csv; скачайте всю папку полёта')
        return [r for r in frames if r.get('rec') == '1']
    by_id = {int(r['frame']): r for r in frames}
    result, previous = [], -1
    with path.open() as stream:
        for index, row in enumerate(csv.DictReader(stream)):
            frame = int(row['frame'])
            if int(row['video_index']) != index or frame <= previous or frame not in by_id:
                raise ValueError('Повреждён video_index.csv: нельзя точно сопоставить кадры')
            source = by_id[frame]
            if int(row['capture_ns']) != int(source['capture_ns']):
                raise ValueError('Метка камеры в video_index.csv не совпадает с frames.csv')
            result.append(dict(source, t=str(int(row['capture_ns'])*1e-9)))
            previous = frame
    return result


def measurement_time(row):
    """@brief Время измерения на часах платы; None при неподтверждённой новой привязке.
    @param row строка mav.csv @return секунды CLOCK_MONOTONIC либо None.
    """
    if 'source_clock' not in row:
        return float(row['t'])
    if row.get('sync_valid') != '1' or row.get('source_clock') != 'boot':
        return None
    try:
        t = float(row['source_us']) * 1e-6 - float(row['sync_offset_s'])
        return t if math.isfinite(t) else None
    except (ValueError, TypeError):
        return None


def interpolate(samples, target, max_gap, angular=False):
    """@brief Интерполяция только между соседними измерениями одной эпохи, без экстраполяции.
    @param samples (время, эпоха, значения) @param target время @param max_gap допустимый разрыв
    @param angular градусы с переходом ±180 @return значения либо None.
    """
    import bisect
    i = bisect.bisect_left(samples, (target,))
    if i < len(samples) and abs(samples[i][0]-target) < 1e-8:
        return samples[i][2]
    if i == 0 or i == len(samples):
        return None
    a, b = samples[i-1], samples[i]
    if b[0] <= a[0] or b[0]-a[0] > max_gap or a[1] != b[1]:
        return None
    k = (target-a[0])/(b[0]-a[0])
    return [x+k*((y-x+180)%360-180 if angular else y-x) for x, y in zip(a[2], b[2])]
