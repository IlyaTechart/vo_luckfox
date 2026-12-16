#!/usr/bin/env python3
"""@file flight_unpack.py
@brief Восстановить журналы VO на ПК. Запуск python3 tools/flight_unpack.py ПАПКА_ПОЛЁТА.
"""
import argparse
import filecmp
import gzip
from pathlib import Path
import re
import shutil
import struct
import sys
import tempfile
import zlib

CHANNELS = ('', 'frames.csv', 'track.csv', 'phase_attempts.csv', 'ccorr.csv',
            'video_index.csv', 'mav.csv', 'gps_track.csv', 'imu.csv', 'range.csv',
            'range_uart.log', 'points.bin', 'status.log')
FIELD = re.compile(rb'%(?:%|ll[du]|zu|[dus]|\+?(?:\.\d{1,2})?[fg])')


def schema(payload):
    """@brief Проверить таблицу из заголовка. @param payload Блок типов. @return Шаблоны и типы."""
    if not payload.endswith(b'\0'):
        raise ValueError('Нет таблицы форматов')
    result = []
    for fmt in payload[:-1].split(b'\0'):
        fields = [token for token in FIELD.findall(fmt) if token != b'%%']
        if not fields or len(fields) > 128 or b'%' in FIELD.sub(b'', fmt) or len(result) >= 254:
            raise ValueError('Неизвестный шаблон полей')
        # В %%llu буквы после экранированного процента остаются текстом.
        template = FIELD.sub(lambda m: m[0].replace(b'%ll', b'%').replace(b'%zu', b'%u'), fmt)
        result.append((template, [f[-1:] for f in fields]))
    return result


def number(data, pos):
    """@brief Прочитать varint. @param data Блок. @param pos Смещение. @return Число и новая позиция."""
    value = 0
    for shift in range(0, 70, 7):
        b = data[pos]
        pos += 1
        if shift == 63 and b > 1:
            raise ValueError('Переполнение целого')
        value |= (b & 127) << shift
        if b < 128:
            return value, pos


def fields(data, pos, formats):
    """@brief Разобрать группу полей. @param data Буфер. @param pos Маркер. @param formats Схема.
    @return Текст и следующая позиция. IndexError означает незавершённую группу.
    """
    code = data[pos + 1]
    pos += 2
    if code == 255:
        size = data[pos] + (data[pos+1] << 8)
        pos += 2
        if pos + size > len(data):
            raise IndexError
        return data[pos:pos+size].hex().upper().encode(), pos + size
    if code >= len(formats):
        raise ValueError(f'Неверный тип полей {code}')
    fmt, kinds = formats[code]
    args = []
    for kind in kinds:
        if kind in (b'd', b'u'):
            value, pos = number(data, pos)
            if kind == b'd':
                value = (value >> 1) ^ -(value & 1)
        elif kind == b's':
            end = data.find(b'\0', pos)
            if end < 0:
                raise IndexError
            value = data[pos:end]
            pos = end + 1
        else:
            size = data[pos]
            pos += 1
            if size not in (4, 8):
                raise ValueError('Неверная длина вещественного числа')
            if pos + size > len(data):
                raise IndexError
            value = struct.unpack_from('<f' if size == 4 else '<d', data, pos)[0]
            pos += size
        args.append(value)
    return fmt % tuple(args), pos


def decode(data, formats, output):
    """@brief Распознать целые группы полей. @param data Байты канала. @param formats Типы.
    @param output Файл. @return Остаток для обработки со следующим блоком.
    """
    pos = 0
    while pos < len(data):
        mark = data.find(b'\xff', pos)
        if mark < 0:
            output.write(data[pos:])
            return b''
        output.write(data[pos:mark])
        try:
            text, pos = fields(data, mark, formats)
        except IndexError:
            if len(data) - mark > 65539:
                raise ValueError('Слишком длинное поле')
            return data[mark:]
        output.write(text)
    return b''


def extract(source, stage, files):
    """@brief Проверить и разделить контейнер. @param source Вход. @param stage Временный каталог.
    @param files Открытые каналы. @return True при наличии завершающего блока.
    """
    if source.read(8) != b'VOFLBIN\x01':
        raise ValueError('Неизвестная версия flight.bin или неполный заголовок')
    formats = None
    pending = {}
    while True:
        start = source.tell()
        header = source.read(4)
        if len(header) < 4:
            break
        # После пропадания питания файловая система может вернуть нули до конца файла.
        if header == bytes(4) and not any(any(part) for part in iter(lambda: source.read(65536), b'')):
            break
        mark, key, size = struct.unpack('<BBH', header)
        if mark != 165 or key >= len(CHANNELS) or size > 4096:
            raise ValueError(f'Ошибка заголовка блока на байте {start}')
        block = source.read(size + 4)
        if len(block) != size + 4:
            break
        payload = block[:-4]
        if zlib.crc32(header + payload) != int.from_bytes(block[-4:], 'little'):
            raise ValueError(f'Ошибка CRC на байте {start}')
        if formats is None:
            if key != 0:
                raise ValueError('Пропущено начало flight.bin')
            formats = schema(payload)
            continue
        if not key:
            if size or source.read(1) or any(pending.values()):
                raise ValueError('Некорректное завершение flight.bin')
            return True
        name = CHANNELS[key]
        if name not in files:
            files[name] = (stage / name).open('w+b')
        if name == 'points.bin':
            files[name].write(payload)
        else:
            pending[key] = decode(pending.get(key, b'') + payload, formats, files[name])
    if formats is None:
        raise ValueError('Оборван заголовок flight.bin')
    return False


def trim_tail(stream, complete):
    """@brief Убрать незаконченную строку при обрыве. @param stream Журнал. @param complete Есть конец."""
    end = stream.tell()
    stream.seek(max(0, end - 65536))
    tail = stream.read()
    if tail and not tail.endswith(b'\n'):
        if complete:
            raise ValueError(f'Неполная строка в {Path(stream.name).name}')
        stream.truncate(end - len(tail) + tail.rfind(b'\n') + 1)


def check_index(index, video, complete):
    """@brief Проверить границы пакетов. @param index Индекс. @param video Видео. @param complete Есть конец."""
    limit = video.stat().st_size if video.exists() else None
    offset = 0
    with index.open('r+b') as stream:
        stream.readline()
        for row in stream:
            values = row.split(b',')
            if len(values) != 7 or int(values[4]) != offset or int(values[5]) <= 0:
                raise ValueError('Нарушен порядок пакетов в video_index.csv')
            offset += int(values[5])
            if limit is not None and offset > limit:
                if complete:
                    raise ValueError('video.h265 короче индекса. Проверьте копию видео')
                stream.truncate(stream.tell() - len(row))
                break


def unpack(folder, force=False):
    """@brief Восстановить полёт. @param folder Каталог. @param force Заменять отличающиеся результаты.
    @return Имена восстановленных файлов.
    """
    with tempfile.TemporaryDirectory(dir=folder, prefix='.unpack-') as tmp:
        stage = Path(tmp)
        files = {}
        try:
            with (folder / 'flight.bin').open('rb') as source:
                complete = extract(source, stage, files)
            for name, stream in files.items():
                if name != 'points.bin':
                    trim_tail(stream, complete)
        finally:
            for stream in files.values():
                stream.close()
        if not complete:
            print('Внимание! Запись оборвана. Восстановлены только целые блоки и строки.', file=sys.stderr)
        if 'video_index.csv' in files:
            check_index(stage / 'video_index.csv', folder / 'video.h265', complete)
        if (folder / 'vo.log.gz').is_file():
            try:
                with gzip.open(folder / 'vo.log.gz', 'rb') as src, (stage / 'vo.log').open('wb') as dst:
                    shutil.copyfileobj(src, dst)
            except (gzip.BadGzipFile, EOFError, zlib.error) as err:
                # Авария при сжатии консоли не должна лишить пользователя телеметрии.
                (stage / 'vo.log').unlink(missing_ok=True)
                print(f'Повреждена консоль vo.log.gz — {err}', file=sys.stderr)
        # Проверяем все каналы до первой замены. Повторный запуск не меняет идентичные файлы.
        names = sorted(p.name for p in stage.iterdir())
        publish = []
        for name in names:
            out = folder / name
            if out.is_symlink() or (out.exists() and not out.is_file()):
                raise ValueError(f'Небезопасный путь {out}')
            if out.exists():
                if filecmp.cmp(stage / name, out, shallow=False):
                    continue
                if not force:
                    raise ValueError(f'{out} уже изменён. Для замены укажите --force')
            publish.append(name)
        for name in publish:
            (stage / name).replace(folder / name)
        return names


def main():
    """@brief Запуск через командную строку. @return Код завершения."""
    parser = argparse.ArgumentParser(description='Восстановить файлы полёта из flight.bin на ПК')
    parser.add_argument('path', type=Path, help='Каталог полёта или flight.bin')
    parser.add_argument('--force', action='store_true', help='Заменить изменённые результаты распаковки')
    args = parser.parse_args()
    folder = args.path.parent if args.path.name == 'flight.bin' else args.path
    try:
        print('Восстановлены ' + ', '.join(unpack(folder, args.force)))
    except (OSError, ValueError, EOFError, zlib.error) as err:
        print(f'Ошибка распаковки {folder} — {err}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
