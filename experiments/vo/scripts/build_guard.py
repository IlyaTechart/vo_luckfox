#!/usr/bin/env python3
"""@file build_guard.py
@brief Контроль памяти WSL. Запуск ./scripts/build_guard.py -- make -C /путь/к/ядру
"""
import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

LOG = Path(__file__).resolve().parents[1] / "desktop/logs/build_guard.log"  # ///< Журнал вне Git.
START = 2560  # ///< Минимум доступной ОЗУ до запуска, МиБ.
WARN = 2048   # ///< Запас для VS Code и системы, МиБ.
STOP = 1536   # ///< Порог остановки даже при свободной подкачке, МиБ.
SWAP = 512    # ///< При меньшей подкачке останавливаем уже на пороге WARN, МиБ.
POLL = 0.25   # ///< Период проверки в секундах.


def memory():
    """@brief Прочитать запас памяти всей WSL, включая влияние редактора.
    @return Доступная ОЗУ и свободная подкачка в МиБ.
    """
    fields = {}
    with open("/proc/meminfo", encoding="ascii") as stream:
        for line in stream:
            name, _, value = line.partition(":")
            if name in ("MemAvailable", "SwapFree"):
                fields[name] = int(value.split()[0]) // 1024
    return fields["MemAvailable"], fields["SwapFree"]


def report(log, message, sample):
    """@brief Показать замер в терминале и сохранить без аргументов команды.
    @param log Открытый журнал или None для разового замера.
    @param message Состояние сборки.
    @param sample Пара значений из memory().
    """
    ram, swap = sample
    line = (f"{time.strftime('%Y-%m-%d %H:%M:%S')} [WSL {os.getpid()}] {message}"
            f" | доступно {ram} МиБ ОЗУ, свободно {swap} МиБ swap")
    print(line, file=sys.stderr, flush=True)
    if log:
        print(line, file=log, flush=True)


def terminate(build):
    """@brief Остановить только свою группу, включая компиляторы и линковщик.
    @param build Процесс, запущенный с start_new_session=True.
    """
    try:
        os.killpg(build.pid, signal.SIGTERM)
        # Родитель может завершиться раньше своих рабочих процессов.
        time.sleep(0.5)
        os.killpg(build.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    build.wait()


def run(command, jobs, log):
    """@brief Проверить ресурсы и следить за командой до её завершения.
    @param command Команда и её аргументы без промежуточного shell.
    @param jobs Максимальная параллельность стандартных сборок.
    @param log Журнал текущего запуска.
    @return Код команды или 125 при защитной остановке.
    """
    sample = memory()
    if sample[0] < START:
        report(log, f"Старт отменён, требуется {START} МиБ ОЗУ", sample)
        return 125

    env = os.environ.copy()
    env["CMAKE_BUILD_PARALLEL_LEVEL"] = str(jobs)
    env["MAKEFLAGS"] = f"-j{jobs}"
    tool = Path(command[0]).name
    if tool in ("make", "gmake", "ninja"):
        command = [command[0], f"-j{jobs}", *command[1:]]
    report(log, f"Запуск {tool}, параллельных задач до {jobs}", sample)
    minimum = sample[0]
    next_log = time.monotonic() + 10
    warning = False
    build = subprocess.Popen(command, env=env, start_new_session=True)
    try:
        while True:
            try:
                code = build.wait(timeout=POLL)
                break
            except subprocess.TimeoutExpired:
                pass
            sample = memory()
            ram, swap = sample
            minimum = min(minimum, ram)
            if ram < STOP or (ram < WARN and swap < SWAP):
                report(log, "Мало памяти, останавливаю группу сборки", sample)
                return 125
            if ram < WARN and not warning:
                report(log, "Мало доступной ОЗУ", sample)
            warning = ram < WARN
            if time.monotonic() >= next_log:
                report(log, "Сборка продолжается", sample)
                next_log = time.monotonic() + 10
    finally:
        # При прерывании или сбое чтения счётчиков не оставляем сборку без надзора.
        if build.returncode is None:
            terminate(build)
    sample = memory()
    minimum = min(minimum, sample[0])
    report(log, f"Код {code}, минимум доступной ОЗУ {minimum} МиБ", sample)
    return code if code >= 0 else 128 - code


def interrupted(signum, frame):
    """@brief Передать прерывание в finally для очистки группы.
    @param signum Полученный сигнал.
    @param frame Прерванный контекст Python.
    """
    raise SystemExit(128 + signum)


def main():
    """@brief Разобрать команду и исключить одновременные тяжёлые сборки.
    @return Код завершения для вызывающего скрипта.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--status", action="store_true", help="только показать память")
    parser.add_argument("--jobs", type=int, choices=(1, 2), default=2)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command
    if command[:1] == ["--"]:
        command = command[1:]
    if args.status and not command:
        report(None, "Состояние", memory())
        return 0
    if not command or args.status:
        parser.error("укажите --status или -- команду сборки")
    if any(s.startswith(("-j", "--jobs", "--parallel")) for s in command[1:]):
        parser.error("задайте --jobs 1 или --jobs 2 перед командой сборки")
    LOG.parent.mkdir(parents=True, exist_ok=True)
    with LOG.open("a", encoding="utf-8") as log:
        try:
            fcntl.flock(log, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            report(None, "Другая сборка уже работает", memory())
            return 125
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, interrupted)
        return run(command, args.jobs, log)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, KeyError, ValueError) as error:
        print(f"Ошибка контроля сборки — {error}", file=sys.stderr)
        sys.exit(125)
