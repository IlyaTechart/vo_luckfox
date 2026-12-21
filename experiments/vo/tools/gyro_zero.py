#!/usr/bin/env python3
"""@file gyro_zero.py
@brief Оценка нуля на заведомо неподвижной серии SCALED_IMU. Запуск с путём к imu.csv.
"""
import argparse
import csv
import math
from statistics import fmean, pstdev


def estimate(rows):
    """@brief Проверить серию целиком. @param rows Строки imu.csv. @return Ноль Y и Z в рад/с."""
    axes = ('ax_m_s2', 'ay_m_s2', 'az_m_s2', 'gx_rad_s', 'gy_rad_s', 'gz_rad_s')
    samples = []
    prev = None
    for row in rows:
        t = int(row['boot_ms'])
        if prev is None:
            epoch, start = int(row['epoch']), t
        elif int(row['epoch']) != epoch or not 0 < t-prev <= 100:
            raise ValueError('Смена эпохи или разрыв потока IMU')
        prev = t
        data = tuple(float(row[key]) for key in axes)
        if not all(map(math.isfinite, data)) or not 9.3 <= math.hypot(*data[:3]) <= 10.3:
            raise ValueError('Проверьте ускорения и неподвижность контроллера')
        if max(map(abs, data[3:])) > .03:
            raise ValueError('Слишком высокая угловая скорость')
        samples.append(data)
    if len(samples) < 200 or prev-start < 10000:
        raise ValueError('Нужно от 10 секунд и 200 отсчётов')
    for i, values in enumerate(zip(*samples)):
        if pstdev(values) > (.08 if i < 3 else .005):
            raise ValueError('Слишком большой разброс измерений')
    return tuple(fmean(v[i] for v in samples) for i in (4, 5))


def main():
    """@brief Напечатать кандидаты для vo.cfg без изменения настроек."""
    parser = argparse.ArgumentParser(description='Только для записи неподвижного контроллера после прогрева')
    parser.add_argument('imu_csv')
    args = parser.parse_args()
    try:
        with open(args.imu_csv, encoding='utf-8-sig', newline='') as stream:
            y, z = estimate(csv.DictReader(stream))
    except (ValueError, KeyError, TypeError, OSError, csv.Error) as error:
        parser.error(str(error))
    print(f'-gyro-bias-y {y:.8f}\n-gyro-bias-z {z:.8f}')


if __name__ == '__main__':
    main()
