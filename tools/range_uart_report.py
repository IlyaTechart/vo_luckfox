"""@file range_uart_report.py
@brief Читаемый журнал дальномера. Запуск: python3 tools/range_uart_report.py КАТАЛОГ_ПОЛЁТА.
"""
import argparse
from collections import Counter
import csv
from itertools import groupby
from pathlib import Path
from tempfile import NamedTemporaryFile


DIRECTIONS = {"TX": "Плата → дальномер", "RX": "Дальномер → плата", "STATUS": "Служба"}
LABELS = {
    "continuous9600": "Запуск непрерывных измерений (9600 бод)",
    "reset": "Команда RESET", "reset_ack": "RESET подтверждён",
    "ack": "Команда подтверждена",
    "no_value": "Ответ без дальности",
    "warmup": "Прогрев GRF-500, эхо исключено из расчёта",
    "opened": "UART открыт", "closed": "UART закрыт", "busy": "UART занят",
    "unavailable": "UART недоступен", "timeout": "Тайм-аут ответа",
    "checksum": "Ошибка контрольной суммы", "footer": "Ошибка конца пакета",
    "unit": "Неизвестная единица измерения", "other": "Неизвестный пакет",
}


def records(path, raw, warnings):
    """@brief Читать целые строки журнала и отмечать повреждения копии в отчёте."""
    with path.open("rb") as stream:
        header = stream.readline().decode("ascii").strip().split(",")
        expected = {"session", "mono_ns", "hex"} | ({"direction", "bytes"} if raw else {"kind", "result", "mm"})
        if not expected.issubset(header):
            raise ValueError(f"{path.name}: неизвестный заголовок")
        for number, line in enumerate(stream, 2):
            if not line.strip(b"\x00\r\n"):
                if b"\x00" in line:
                    warnings.append(f"{path.name}, строка {number} — {line.count(bytes(1))} нулевых байт в файле вне CSV.")
                continue
            try:
                if not line.endswith(b"\n") or b"\x00" in line:
                    raise ValueError
                fields = line.decode("ascii").rstrip("\r\n").split(",")
                if len(fields) != len(header):
                    raise ValueError
                row = dict(zip(header, fields))
                row["ns"] = int(row["mono_ns"])
                payload = bytes.fromhex(row["hex"])
                if raw and len(payload) != int(row["bytes"]):
                    raise ValueError
                if not raw:
                    row["mm"] = int(row["mm"])
                row["hex"] = payload.hex(" ").upper()
            except (UnicodeError, ValueError):
                warnings.append(f"{path.name}, строка {number} — повреждена или не дописана.")
                continue
            yield row


def camera_start(directory):
    """@brief Вернуть метку первого записанного кадра, если она есть в индексе."""
    path = directory / "video_index.csv"
    if path.is_file():
        with path.open(encoding="ascii", errors="replace") as stream:
            row = next(csv.DictReader(stream), {})
            stamp = row.get("capture_ns") or ""
            if row.get("video_index") == "0" and stamp.isdigit():
                return int(stamp)
    return None


def report(directory):
    """@brief Создать range_uart.txt рядом с исходниками, заменив прежний отчёт после полной записи."""
    parsed = directory / "range.csv"
    raw = directory / "range_uart.log"
    if not parsed.is_file() and not raw.is_file():
        raise ValueError("В каталоге нет журналов дальномера")
    warnings = []
    events = list(records(parsed, False, warnings)) if parsed.is_file() else []
    origin = camera_start(directory)
    basis = "от первого записанного кадра"
    if origin is None:
        first_raw = next(records(raw, True, []), None) if raw.is_file() else None
        origin = min((r["ns"] for r in [*events[:1], first_raw] if r), default=0)
        basis = "от первого события UART"
    def clock(row):
        return f'{(row["ns"] - origin) / 1e9:.3f}'.replace(".", ",")

    counts = Counter(r["result"] for r in events if r["kind"] == "RX")
    target = directory / "range_uart.txt"
    with NamedTemporaryFile("w", encoding="utf-8", dir=directory, delete=False) as out:
        tmp = Path(out.name)
        try:
            print(f"Дальномер JC02-1 · запись {directory.name}", file=out)
            print(f"Время в секундах {basis} (по часам платы).", file=out)
            if events:
                print(f"Ответы с расстоянием — {counts['ok']}, без дальности — {counts['no_value']}.", file=out)
                if counts['warmup']:
                    print(f"Ответы во время прогрева GRF-500 — {counts['warmup']}.", file=out)
                print("\nХРОНОЛОГИЯ\nВремя, с     Направление         Событие", file=out)
            else:
                print("Разобранных событий нет.", file=out)
            # Группируем только одинаковые соседние ответы без дальности в одной сессии.
            for _, group in groupby(events, key=lambda r: (r["session"], r["kind"], r["result"], r["hex"])):
                batch = list(group)
                compact = len(batch) > 1 and batch[0]["result"] == "no_value"
                for row in batch[:1] if compact else batch:
                    ts = clock(row)
                    label = LABELS.get(row["result"], row["result"])
                    if row["result"] == "ok":
                        label = f'Расстояние {row["mm"]/1000:.3f} м'.replace(".", ",")
                    if compact:
                        ts += "…" + clock(batch[-1])
                        label += f" ({len(batch)} подряд)"
                    direction = DIRECTIONS.get(row["kind"], row["kind"])
                    print(f"{ts:>15}  {direction:<18}  {label}", file=out)
                    if row["hex"]:
                        print(f"                   HEX  {row['hex']}", file=out)
            if raw.is_file():
                print("\nПОЛНЫЙ ОБМЕН UART\nКаждая строка — одна запись TX или чтение RX порта. Границы чтений могут разделять пакет.", file=out)
                for row in records(raw, True, warnings):
                    direction = DIRECTIONS.get(row["direction"], row["direction"])
                    print(f'{clock(row):>9} с  {direction:<18}  {row["bytes"]:>3} байт  {row["hex"]}', file=out)
            if warnings:
                print("\nПримечания к файлам", *warnings, sep="\n", file=out)
            out.flush()
            tmp.replace(target)
        finally:
            tmp.unlink(missing_ok=True)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Расшифровать UART дальномера из каталога полёта")
    parser.add_argument("directory", type=Path)
    print(report(parser.parse_args().directory))
