"""@file flight_timing.py
@brief Подтверждённые кадры и исходное время телеметрии новых записей; совместимость со старыми.
"""
import csv
import math


def log_rows(path, complete_lines=False):
    """@brief Прочитать строки до нулевого хвоста после потери питания.
    @param path Файл CSV. @param complete_lines Требовать перевод строки в конце записи.
    @return Итератор по полным наборам полей.
    """
    with path.open() as stream:
        def lines():
            for line in stream:
                if "\0" in line or (complete_lines and not line.endswith("\n")):
                    break
                if not line.startswith("#"):
                    yield line
        for row in csv.DictReader(lines()):
            if None not in row and None not in row.values():
                yield row


def recorded_frames(directory, frames, index_tail=False):
    """@brief Связать видеокадры с VO по подтверждениям кодера, без сдвига после пропуска.
    @param directory папка записи @param frames строки frames.csv @return строки в порядке видео.
    """
    path = directory / 'video_index.csv'
    if not path.exists():
        if frames and 'capture_ns' in frames[0]:
            raise ValueError('Новая запись требует video_index.csv; скачайте всю папку полёта')
        return [r for r in frames if r.get('rec') == '1']
    by_id = {int(r['frame']): r for r in frames}
    last_logged = max(by_id,default=-1)
    result, previous, last_capture = [], -1, -1
    # Учитываем только пакет, целиком попавший на диск. Поддерживаем и каталоги одних журналов.
    video = directory / 'video.h265'
    size = video.stat().st_size if video.is_file() else None
    end = 0
    for index, row in enumerate(log_rows(path, complete_lines=True)):
        if 'byte_offset' in row and 'byte_length' in row:
            length = int(row['byte_length'])
            if length <= 0 or int(row['byte_offset']) != end:
                raise ValueError('Нарушены границы пакетов в video_index.csv')
            end += length
            if size is not None and end > size:
                break
        frame = int(row['frame'])
        capture = int(row['capture_ns'])
        if int(row['video_index']) != index or frame <= previous or capture <= last_capture:
            raise ValueError('Повреждён video_index.csv: нельзя точно сопоставить кадры')
        if frame not in by_id:
            if 'camera_sequence' not in row and (not index_tail or frame <= last_logged or not result):
                raise ValueError('Нет подтверждённой временной привязки кадра')
            # После обрыва frames.csv индекс кодера ещё содержит время съёмки.
            source = {'frame':str(frame), 'capture_ns':row['capture_ns']}
        else:
            source = by_id[frame]
        if capture != int(source['capture_ns']):
            raise ValueError('Метка камеры в video_index.csv не совпадает с frames.csv')
        result.append(dict(source, t=str(capture*1e-9)))
        previous, last_capture = frame, capture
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
