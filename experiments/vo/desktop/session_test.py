"""Два PTY, настоящие процессы датчиков и штатные сценарии автозаписи в отдельном временном каталоге."""
import csv
import fcntl
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import time

probe = Path(sys.argv[1]).resolve()
scripts = Path(__file__).resolve().parents[1] / 'scripts/board'


def wait(check, reason, seconds=8):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        time.sleep(.04)
    raise AssertionError(reason)


def mav(msg, extra, payload):
    data = bytes([len(payload), 0, 0, 0, 1, 1, msg, 0, 0]) + payload
    crc = 0xffff
    for b in data + bytes([extra]):
        t = (crc & 255) ^ b
        t ^= (t << 4) & 255
        crc = (crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)
    return b'\xfd' + data + struct.pack('<H', crc)


def children(pid):
    tasks = Path('/proc', str(pid), 'task')
    return [int(n) for f in tasks.glob('*/children') for n in f.read_text().split()]


def active(pid):
    stat = Path('/proc', str(pid), 'stat')
    try:
        return stat.read_text().rsplit(')', 1)[1].split()[0] != 'Z'
    except (FileNotFoundError, ProcessLookupError):
        # Если процесс завершился после открытия stat, чтение /proc может вернуть ESRCH.
        return False


with tempfile.TemporaryDirectory() as temp:
    root = Path(temp)
    for directory in ('flights', 'userdata', 'led', 'run', 'tmp'):
        (root / directory).mkdir()
    for name in ('rangefinder', 'flight_controller', 'vo', 'vo_phase', 'vo_klt', 'vo_ccorr'):
        (root / 'userdata' / name).symlink_to(probe if name.startswith('vo') else probe.parent / name)
    (root / 'userdata/vo.cfg').touch()
    # Изменяются только системные пути. Штатные процессы и flock остаются настоящими.
    for name in ('flight_run.sh', 'flight_control.sh'):
        body = (scripts / name).read_text()
        for path, target in [('/run/vo-', 'run/vo-'), ('/tmp/flight.stop', 'tmp/flight.stop'),
                             ('/flights', 'flights'), ('/userdata', 'userdata'),
                             ('/sys/class/leds/work', 'led')]:
            body = body.replace(path, str(root / target))
        (root / name).write_text(body)
        (root / name).chmod(0o755)
    (root/'userdata/flight_run.sh').symlink_to(root/'flight_run.sh')
    laser, ls = pty.openpty()
    fc, fs = pty.openpty()
    env = dict(os.environ, PROBE_LOCK=str(root/'run/vo-session.lock'), PROBE_RANGE=os.ttyname(ls),
               PROBE_FC=os.ttyname(fs), PROBE_ENDPOINT='@vo.session.test.' + str(os.getpid()))
    # Не обращаться к настоящим процессам vo на ПК при выполнении платы в песочнице теста.
    pidof = root / 'pidof'
    pidof.write_text('#!/bin/sh\nfound=1\nfor f in /proc/[0-9]*/exe; do\n'
                     '  [ "$(readlink "$f")" = "$TEST_OWNER" ] || continue\n'
                     '  pid=${f%/exe}; echo "${pid##*/}"; found=0\ndone\nexit "$found"\n')
    pidof.chmod(0o755)
    env.update(PATH=str(root) + ':' + env['PATH'], TEST_OWNER=str(probe))
    heartbeat = mav(0, 50, bytes([0, 0, 0, 0, 1, 3, 0, 0, 3]))
    gps = mav(24, 24, bytes(28) + bytes([3, 9]))
    imu = mav(26, 170, struct.pack('<I9h', 1234, 1, 2, 3, 100, -200, 300, 0, 0, 0))
    payload = bytes.fromhex('1700850000002A') + bytes(14) + b'\x01'
    measurement = b'\xae\xa7' + payload + bytes([sum(payload) % 256, 0xbc, 0xbe])

    def received(folder):
        os.write(fc, heartbeat + imu + gps)
        os.write(laser, measurement)
        log = folder / 'vo.log'
        return log.exists() and 'both sensors received' in log.read_text()

    # Скрипт запускается в отдельной группе, чтобы убрать стенд и при провале проверки.
    runner = subprocess.Popen(['sh', str(root/'flight_run.sh')], env=env, start_new_session=True)
    try:
        for number in (1, 2):
            folder = wait(lambda: next((root/'flights').glob(f'{number:03}_*'), None), 'нет каталога записи')
            wait(lambda: received(folder), 'нет одновременных данных')
            owner = next(p for p in children(runner.pid) if Path('/proc',str(p),'exe').resolve() == probe)
            sensors = children(owner)
            assert len(sensors) == 2
            assert subprocess.run([str(probe), '-rec', ''], env=env).returncode == 1, 'второй сеанс'
            if number == 1:
                # Пока ФК ещё держит журналы после гибели родителя, новый сеанс занять плату не может.
                fc_pid = next(p for p in sensors if Path('/proc', str(p), 'exe').resolve().name == 'flight_controller')
                os.kill(fc_pid, signal.SIGSTOP)
                try:
                    os.kill(owner, signal.SIGKILL)
                    wait(lambda: not active(owner), 'владелец остался жив')
                    with open(env['PROBE_LOCK']) as lock:
                        try:
                            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        except BlockingIOError:
                            pass
                        else:
                            raise AssertionError('блокировка потеряна до выхода ФК')
                finally:
                    os.kill(fc_pid, signal.SIGCONT)
                wait(lambda: not any(map(active, sensors)), 'датчики пережили владельца')
            else:
                subprocess.run(['sh', str(root/'flight_control.sh')], env=env, check=True, timeout=20)
                assert runner.wait(timeout=2) == 0 and not any(map(active, [owner, *sensors]))
                assert 'vo_exit_code=0' in (folder/'manifest.txt').read_text()
                if env.get("PROBE_BIN"):
                    assert (folder/'vo.log.gz').is_file() and not (folder/'range.csv').exists()
                    subprocess.run([sys.executable, scripts.parents[1]/'tools/flight_unpack.py', folder], check=True)
                    assert 'both sensors received' in (folder/'vo.log').read_text()
                    with (folder/'imu.csv').open() as f:
                        assert any(r['boot_ms'] == '1234' and float(r['gy_rad_s']) == -0.2 for r in csv.DictReader(f))
                assert 'closed' in (folder/'range.csv').read_text()
                with (folder/'gps_track.csv').open() as f:
                    assert any(r['fix'] == '3' for r in csv.DictReader(f))
                assert ',GPS,' in (folder/'mav.csv').read_text()
                assert subprocess.run([str(probe), '-rec', str(folder)], env=env).returncode == 1
        assert len(list((root/'flights').glob('[0-9]*_*'))) == 2
        # Ручной запуск использует тот же сценарий после предыдущего stop; повтор команды идемпотентен.
        control = [str(root/'flight_control.sh')]
        try:
            subprocess.run(control + ['start'], env=env, check=True, timeout=3)
            folder = wait(lambda: next((root/'flights').glob('003_*'), None), 'нет ручной записи')
            wait(lambda: received(folder), 'нет датчиков после ручного запуска')
            repeated = subprocess.check_output(control + ['start'], env=env, text=True, timeout=3)
            assert 'already running' in repeated
        finally:
            subprocess.run(control + ['stop'], env=env, check=True, timeout=20)
        assert len(list((root/'flights').glob('[0-9]*_*'))) == 3
    finally:
        if runner.poll() is None:
            os.killpg(runner.pid, signal.SIGTERM)
            runner.wait(timeout=5)
        for fd in (fc, fs, laser, ls):
            os.close(fd)
