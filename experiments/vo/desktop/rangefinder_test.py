"""Сквозная проверка процесса дальномера на PTY и настоящем Unix-сокете."""
import csv
import os
import pathlib
import pty
import select
import socket
import struct
import subprocess
import sys
import tempfile
import time


def measurement(dm):
    data = bytes.fromhex("17 00 85 00 00") + dm.to_bytes(2, "big") + bytes(14) + b"\x01"
    return b"\xae\xa7" + data + bytes([sum(data) & 255, 0xbc, 0xbe])


def until(sock, result):
    end = time.monotonic() + 4
    while time.monotonic() < end:
        sock.settimeout(max(0.01, end - time.monotonic()))
        magic, version, kind, session, seq, stamp, mm, code = struct.unpack(
            ">2sBBQQQi16s", sock.recv(256))
        assert magic == b"RF" and version == 1 and stamp > 0
        if code.rstrip(b"\0").decode() == result:
            return session, seq, kind, mm
    raise AssertionError(result)


with tempfile.TemporaryDirectory() as tmp:
    log = pathlib.Path(tmp) / "range.csv"
    path = tmp + "/rx"
    master, slave = pty.openpty()
    args = [sys.argv[1], os.ttyname(slave), path, str(log)]
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as rx:
        proc = subprocess.Popen(args + ["--trace-uart"])
        try:
            assert select.select([master], [], [], 4)[0]
            assert os.read(master, 8) == bytes.fromhex("AE A7 04 00 0E 12 BC BE")
            rx.bind(path)  # подписчик появился после старта службы
            good = measurement(42)
            bad = bytearray(good)
            bad[-3] ^= 1
            os.write(master, b"noise" + bad + good[:7])
            until(rx, "checksum")
            os.write(master, good[7:] + measurement(0))
            session, seq, kind, mm = until(rx, "ok")
            assert kind == 1 and mm == 4200
            assert until(rx, "no_value") == (session, seq + 1, 1, -1)
            assert until(rx, "timeout")[2] == 2
            os.close(master)
            until(rx, "closed")
        finally:
            proc.terminate()
            proc.wait(timeout=3)
            os.close(slave)
        assert proc.returncode == 0
        with log.open() as f:
            rows = list(csv.DictReader(f))
        assert any(r["result"] == "ok" and r["hex"] == good.hex().upper() for r in rows)
        assert rows[0]["ipc_sent"] == "0"
        with (log.parent / "range_uart.log").open() as f:
            trace = list(csv.DictReader(f))
        assert all(int(r["bytes"]) == len(bytes.fromhex(r["hex"])) and int(r["session"]) == session for r in trace)
        def wire(direction):
            return b"".join(bytes.fromhex(r["hex"]) for r in trace if r["direction"] == direction)
        assert wire("RX") == b"noise" + bad + good + measurement(0)
        assert wire("TX").startswith(bytes.fromhex("AE A7 04 00 0E 12 BC BE"))
        proc = subprocess.Popen(args)
        try:
            assert until(rx, "unavailable")[0] != session
        finally:
            proc.terminate()
            proc.wait(timeout=3)
        assert log.read_text().count("session,seq") == 1
