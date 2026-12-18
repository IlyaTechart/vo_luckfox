"""@file phase_usb128_test.py
@brief Проверить пакеты Y128 без платы. Запуск через ctest -R phase_usb128.
"""
import random
import struct
import subprocess
import sys
import tempfile
from pathlib import Path


def check():
    """@brief Сопоставить два входа ФК и проверить отказ на повреждённом потоке."""
    exe = sys.argv[1]
    frame = bytearray(random.Random(17).randbytes(1920 * 1080))
    # Ниже порога лазера остаётся текстура. Одна метка точно попадает на сетку выборки.
    frame = frame.translate(bytes(i % 180 for i in range(256)))
    for y in range(150, 162):
        frame[y * 1920 + 960:y * 1920 + 972] = bytes([255]) * 12
    raw = bytes(frame) + bytes(frame[15:] + frame[:15])
    packed = subprocess.check_output([exe, '--pack-128'], input=raw)
    size = 24 + 128 * 72
    assert len(packed) == 2 * size
    magic, first, x, y, w, h = struct.unpack_from('!6I', packed)
    assert (magic, first) == (0x59313238, 0) and x <= 960 < x+w and y <= 150 < y+h
    assert struct.unpack_from('!I', packed, size+4)[0] == 1
    assert subprocess.run([exe, '--pack-128'], input=b'bad').returncode == 6
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        (d/'laser').write_text('')
        (d/'cfg').write_text('-camera imx290\n-phase-width 64\n-phase-ortho 1\n'
                             '-klt-lens-imx290 1440,1440,960,540,0,0,0,0,0\n')
        (d/'meta').write_text('0 7 1 1 0 0 0 35 1 1\n1 9 1.08 1 0 0 0 35 1 1.08\n')
        cmd = [exe, d/'cfg', d/'meta', d/'laser']
        full = subprocess.check_output(cmd, input=raw)
        small = subprocess.check_output([*cmd, '--usb-128'], input=packed)
        # Измеренное время отличается, все поля движения должны совпасть.
        for result in (full, small):
            assert len(result.splitlines()) == 3
        for a, b in zip(full.splitlines(), small.splitlines()):
            left, right = a.split(b','), b.split(b',')
            assert left[:12]+left[13:] == right[:12]+right[13:]
        (d/'gyro').write_text('0 1 1 1 0 .1\n1 1.08 2 1.04 0 .1 1.08 0 .1\n')
        for mode in ('heading', 'position', 'both'):
            study = [*cmd, '--phase-study', mode, '--gyro', d/'gyro']
            original = subprocess.check_output(study, input=raw).splitlines()
            reduced = subprocess.check_output([*study, '--usb-128'], input=packed).splitlines()
            assert len(original) == len(reduced) == 3
            assert (b'mean_age_s' in reduced[0]) == (mode != 'heading')
            for a, b in zip(original, reduced):
                left, right = a.split(b','), b.split(b',')
                assert left[:12]+left[13:] == right[:12]+right[13:]
        wide = subprocess.run([*cmd, '--phase-study', 'both', '--gyro', d/'gyro',
                               '--usb-128', '-phase-width', '128'], input=packed,
                              capture_output=True, check=True)
        assert len(wide.stdout.splitlines()) == 3
        assert b'PHASE input=128x72 grid=128x72' in wide.stderr
        assert wide.stderr.count(b'PHASE_MS ') == 2
        assert subprocess.run([*cmd, '--usb-128', '--phase-study', 'both'], input=packed).returncode == 1
        for broken in (packed[:-1], packed[size:], packed + b'x',
                       packed[:8]+struct.pack('!I', 1921)+packed[12:]):
            run = subprocess.run([*cmd, '--usb-128'], input=broken, capture_output=True)
            assert run.returncode in (6, 7)


if __name__ == '__main__':
    check()
