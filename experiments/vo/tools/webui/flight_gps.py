"""@file flight_gps.py
@brief GPS из записи полёта с отметками времени приёма по монотонным часам платы.
"""
import csv
import math


def board_gps_points(path):
    """@brief Возвращает по порядку (время платы, широта, долгота, спутники) для 3D-фиксаций."""
    last_time = -math.inf
    with open(path, encoding='ascii', errors='replace', newline='') as stream:
        for row in csv.DictReader(stream):
            try:
                t = float(row['t'])
                lat, lon = float(row['lat']), float(row['lon'])
                fix, sats = int(row['fix']), int(row['sats'])
            except (KeyError, TypeError, ValueError):
                continue
            if (fix >= 3 and math.isfinite(t) and t > last_time
                    and -90 <= lat <= 90 and -180 <= lon <= 180):
                last_time = t
                yield t, lat, lon, sats


def has_board_gps(path):
    """@brief Есть ли хотя бы 10 секунд GPS для сравнения в скачанной записи."""
    try:
        points = board_gps_points(path)
        try:
            first = next(points, None)
            return first is not None and any(p[0] - first[0] >= 10 for p in points)
        finally:
            points.close()
    except FileNotFoundError:
        return False
