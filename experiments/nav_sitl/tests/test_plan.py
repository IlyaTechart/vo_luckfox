"""@file test_plan.py
@brief Проверка расписания. Запуск python -m unittest discover -s tests из nav_sitl.
"""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import numpy as np

BASE = Path(__file__).resolve().parents[1]  ##< Каталог стенда.
sys.path.insert(0, str(BASE))
import run


class TestPlan(unittest.TestCase):
    """@brief Доли пути считаются по общему опорному движению."""

    def test_paths(self):
        """@brief Неравномерная скорость, одна прямая, затем поворот."""
        with TemporaryDirectory(dir=BASE) as folder:
            p = Path(folder)
            t = np.arange(501)*.2
            d = t*t*.01
            np.savetxt(p/'gps.csv', np.c_[t,d,t*0], delimiter=',', header='t,n,e')
            high, gaps, _ = run.plan(p, 'dropout', 0, 100)
            np.testing.assert_allclose(high, np.sqrt([[2000,7500]]), atol=.001)
            np.testing.assert_allclose(gaps, [[np.sqrt(5000),np.sqrt(5000)+8]], atol=.001)
            for scenario in ['original','offset','loss','repeat','return']:
                self.assertEqual(run.plan(p, scenario, 0, 100)[0], high)
            self.assertIsNone(run.plan(p, 'turn', 0, 100))
            np.savetxt(p/'gps.csv', np.c_[t,2*np.minimum(t,50),2*np.maximum(t-50,0)],
                       delimiter=',', header='t,n,e')
            self.assertEqual(run.plan(p, 'turn', 0, 100)[0], [[50,100]])
            self.assertEqual(run.plan(p, 'gps', 0, 100), ([],[],'none'))
