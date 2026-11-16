"""@file test_full_flight_report.py
@brief Проверки метрик дрейфа: постоянные оси не дают ошибки, неверный масштаб не скрывается.
"""
import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import full_flight_report as report


class ReportTests(unittest.TestCase):
    """@brief Аналитические траектории для проверки оценки относительно GPS."""

    def test_rotation_and_scale(self):
        """@brief Поворот/зеркальность исключаются, но ошибка масштаба остаётся в основных метриках."""
        t = np.arange(0,121,.1)
        xy = np.column_stack((np.sin(t/15)*20,t/3))
        a = .7
        rotation = np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
        rotated = (xy*np.array([1,-1]))@rotation.T
        m,_ = report.evaluate(t,rotated,t,xy,np.ones(len(t)))
        self.assertLess(m['rmse_m'],1e-10)
        m,_ = report.evaluate(t,rotated*.5,t,xy,np.ones(len(t)))
        self.assertGreater(m['rmse_m'],5)
        self.assertAlmostEqual(m['diagnostic_scale'],2)

    def test_gps_gap(self):
        """@brief Нельзя оценивать дрейф по GPS, выдуманному внутри разрыва."""
        t = np.arange(0,121,.1)
        xy = np.column_stack((t,np.sin(t)))
        keep = (t<50)|(t>55)
        m,_ = report.evaluate(t,xy,t[keep],xy[keep],np.ones(keep.sum()))
        self.assertGreaterEqual(m['gps_excluded'],5)
        self.assertLess(m['rmse_m'],1e-10)


if __name__=='__main__':
    unittest.main()
