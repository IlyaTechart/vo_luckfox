"""@file test_ground_check.py
@brief Проверить границы пакетов и известное движение без запуска SITL. Запуск unittest discover.
"""
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ground_check as check


class GroundTest(unittest.TestCase):
    """@brief Проверки модели без доступа к UART и сети."""

    def test_delay(self):
        """@brief Добавляем отсчёты только до отрыва, в конце сохраняем исходные интервалы."""
        original = [(9.,200000,[.02,0.,0.],[.1,0.,0.],65.)]
        sample = 6.4, original, {}
        for prefix in ['', 'lift']:
            a = check.scenario('062-'+prefix+'gap',sample)
            b = check.scenario('062-'+prefix+'ground',sample)
            self.assertEqual(a,b[-1:])
            self.assertEqual(len(b),32)
            for t,dt,angles,xyz,_ in b[:-1]:
                self.assertLess(t,6.4)
                self.assertEqual(dt,200000)
                self.assertEqual(angles+xyz,[0.]*6)
            if prefix:
                self.assertLess(a[0][3][2],0)
                self.assertAlmostEqual(a[0][3][0],-a[0][3][2]/2)
            else:
                self.assertEqual(a,original)

    def test_reference(self):
        """@brief Проверить путь и согласованность скорости с ускорением модели."""
        source = 0., [], {}
        for fun,t in [(check.cart,6.7),(check.rise,1.2)]:
            h = 1e-5
            before,after = fun(t-h),fun(t+h)
            for i in (0,1):
                self.assertAlmostEqual((after[i]-before[i])/(2*h),fun(t)[i+1])
        self.assertEqual(check.rise(3.),(1.,0.,0.))
        valid = check.scenario('motion-valid',source)
        frozen = check.scenario('motion-frozen',source)
        self.assertEqual(len(frozen),len(valid))
        self.assertAlmostEqual(sum(v[3][0] for v in valid),check.cart(valid[-1][0])[0])
        self.assertTrue(all(v[3]==[0.]*3 for v in frozen))
        self.assertEqual(check.scenario('motion-drop',source)[-1][0],6.)
