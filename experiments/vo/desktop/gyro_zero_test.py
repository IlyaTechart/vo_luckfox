"""@file gyro_zero_test.py
@brief Проверка нуля и отказа при движении или пропусках. Запуск через CTest.
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from gyro_zero import estimate

rows = [dict(boot_ms=i*40, epoch=1, ax_m_s2=0, ay_m_s2=0, az_m_s2=-9.81,
             gx_rad_s=0, gy_rad_s=.002, gz_rad_s=-.003) for i in range(251)]
assert estimate(rows) == (.002, -.003)
for change in (dict(epoch=2), dict(boot_ms=20000), dict(gy_rad_s=.15), dict(az_m_s2='nan')):
    try:
        estimate(rows[:-1]+[dict(rows[-1], **change)])
    except ValueError:
        continue
    raise AssertionError(change)
