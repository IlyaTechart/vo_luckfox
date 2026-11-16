"""@file test_research_distance.py
@brief Проверки общей длины и исключения разрывов GPS/VO.
"""
import csv
import math
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'webui'))
from research_distance import compare_distance


class DistanceTests(unittest.TestCase):
    """@brief Контроль известного движения без подгонки масштаба."""

    def test_lengths_and_gaps(self):
        """@brief GPS 10 м, VO 12 м; пропущенная высота исключает целую секунду у обоих."""
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'mav.csv'
            with path.open('w') as stream:
                w = csv.writer(stream)
                w.writerow(['t','msg','fix','lat','lon'])
                for i in range(101):
                    t = i/10
                    w.writerow([t,'GPS',3,'',''])
                    w.writerow([t,'POS','',45+t/6378137*180/math.pi,19])
            frames = [dict(t=i/10,x_m=i*.12,y_m=0) for i in range(101)]
            d = compare_distance(frames,path)
            self.assertAlmostEqual(d['gps_m'],10,places=5)
            self.assertAlmostEqual(d['vo_m'],12)
            self.assertAlmostEqual(d['difference_pct'],20,places=4)
            frames[35]['x_m'] = None
            d = compare_distance(frames,path)
            self.assertAlmostEqual(d['coverage_s'],9)
            self.assertAlmostEqual(d['gps_m'],9,places=5)
            self.assertAlmostEqual(d['vo_m'],10.8)
            rows = path.read_text().splitlines()
            path.write_text('\n'.join([rows[0]]+[r for r in rows[1:] if not 6 < float(r.split(',')[0]) < 7]))
            d = compare_distance(frames,path)
            self.assertAlmostEqual(d['coverage_s'],8)
            self.assertAlmostEqual(d['gps_m'],8,places=5)

    def test_missing(self):
        """@brief Отсутствие источника не превращается в нулевую ошибку."""
        self.assertFalse(compare_distance([],Path('/nonexistent'))['available'])
