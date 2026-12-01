"""Проверка IPC-приёмника VO и настоящего процесса rangefinder после потери и возврата UART."""
import math
import os
import pathlib
import pty
import select
import signal
import subprocess
import sys
import tempfile
import time


def command(master):
    assert select.select([master], [], [], 5)[0], "нет команды UART"
    assert os.read(master, 8) == bytes.fromhex("AE A7 04 00 0E 12 BC BE")


def measurement(raw):
    payload = bytes.fromhex("17 00 85 00 00") + raw.to_bytes(2, "big") + bytes(14) + b"\x01"
    return b"\xae\xa7" + payload + bytes([sum(payload) & 255, 0xbc, 0xbe])


def state(proc):
    proc.stdin.write(b"?")
    proc.stdin.flush()
    assert select.select([proc.stdout], [], [], 2)[0]
    count, height = proc.stdout.readline().split()
    return int(count), float(height)


def await_state(proc, count, height):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        n, value = state(proc)
        if n == count and (value == height or math.isnan(value) and math.isnan(height)):
            return
        time.sleep(.01)
    raise AssertionError((n, value, count, height))


def child_pid(proc):
    root = pathlib.Path("/proc", str(proc.pid), "task")
    return int(next(p.read_text().strip() for p in root.glob("*/children") if p.read_text().strip()))


with tempfile.TemporaryDirectory() as temp:
    master, slave = pty.openpty()
    name = "@vo.range.test." + str(os.getpid())
    args = [sys.argv[1], os.ttyname(slave), name, temp + "/range.csv"]
    with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
        try:
            command(master)
            # Второй экземпляр не может забрать сокет у работающего VO.
            assert subprocess.run(args, stdin=subprocess.DEVNULL).returncode == 1
            os.write(master, measurement(42))
            await_state(proc, 1, math.nan)
            os.write(master, measurement(43))
            await_state(proc, 2, 4.3)
            os.kill(child_pid(proc), signal.SIGKILL)
            await_state(proc, 0, math.nan)
            command(master)
            os.write(master, measurement(43))
            await_state(proc, 1, math.nan)
            os.write(master, measurement(44))
            await_state(proc, 2, 4.4)
            await_state(proc, 0, math.nan)  # тишина дольше 1,5 секунды
            last_pid = child_pid(proc)
        finally:
            proc.stdin.close()
            proc.wait(timeout=5)
            os.close(master)
            os.close(slave)
        assert proc.returncode == 0 and not pathlib.Path("/proc", str(last_pid)).exists()
