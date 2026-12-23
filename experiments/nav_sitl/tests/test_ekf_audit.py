"""@file test_ekf_audit.py
@brief Проверка расчёта по журналам VISO и XKFD через unittest discover.
"""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ekf_audit import summarize


class AuditTest(unittest.TestCase):
    """@brief Границы интервалов, допуски и пропуски."""

    def test_gate(self):
        """@brief Порог строгий. Один прошедший компонент исключает полный отказ."""
        rows = [[0, 5, -10, 0, 1, 4, 1], [1, -5, 10, 6, 1, 4, 1],
                [2, 5, 10, 6, 1, 4, 1]]
        r = summarize([[0, 90], [1.5, 90], [2, 0]], rows, 0, 2, .1, .9)
        self.assertEqual(r['outside_xyz'], [2, 2, 1])
        self.assertEqual(r['outside_all'], 1)
        self.assertEqual(r['viso'], 2)
        self.assertEqual(r['max_viso_gap_s'], 1.5)
        self.assertAlmostEqual(r['sigma_median_mps'], .18)

    def test_missing(self):
        """@brief Нет статистики до появления ненулевых дисперсий."""
        r = summarize([], [[2, 0, 0, 0, 0, 0, 0]], 1, 6, .1, .9)
        self.assertEqual(r['xkfd'], 1)
        self.assertEqual(r['usable'], 0)
        self.assertEqual(r['outside_all'], 0)
        self.assertEqual(r['max_viso_gap_s'], 5)
        self.assertIsNone(r['sigma_median_mps'])
