"""@file test_analysis.py
@brief Проверка метрик стенда. Запуск tools/webui/.venv/bin/python experiments/nav_sitl/tests/test_analysis.py.
"""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parents[1]  ##< Каталог инструментов.
sys.path.insert(0,str(HERE))
import analysis


class ReportTest(unittest.TestCase):
    """@brief Горизонтальный трек, пропуски и подтверждение переключения."""

    def setUp(self):
        """@brief Создать синтетическую запись с шагами вправо при курсе 90°."""
        tmp = TemporaryDirectory(dir=HERE)
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name)/'test'
        self.out.mkdir()
        self.meta = dict(key='10',scenario='return',flight=str(self.out),start=0.,end=5.,
                         mode='sitl',high=[[1.,3.]],profile='switch')
        self.t = np.arange(50) / 10
        gps = 't,n,e\n'+''.join(f'{t},{10-t},5\n' for t in self.t[::2])
        (self.out/'gps.csv').write_text(gps)
        frames = 'frame,t,mode,x,y,h,roll,pitch,yaw,psi,rotation,response,reason\n'
        for i,t in enumerate(self.t):
            frames += f'{i},{t},OK,{t},0,4,0,0,{np.pi/2},0,0,1,laser_confirmed\n'
        (self.out/'frames.csv').write_text(frames)
        self.switch = (self.t>=1)&(self.t<3)
        self.msg = [[1.1,'MSG','EKF3 IMU0 fusing odometry']]

    def analyze(self):
        """@brief Задать искусственный снос EKF3 с мгновенной коррекцией при возврате."""
        t = self.t
        raw = np.c_[t, -t, self.switch*4., -np.ones(len(t)), np.zeros((len(t),2))]
        fc = (raw, np.ones(len(t),bool), np.c_[t,2*self.switch],
              self.msg, t[self.switch], t[self.switch], np.c_[t,~self.switch])
        (self.out/'manifest.json').write_text(json.dumps(self.meta))
        with patch.object(analysis,'_fc',return_value=fc):
            return analysis.report(self.out)

    def test_switch(self):
        """@brief Конец участка отличается от финиша после GPS."""
        m = self.analyze()
        self.assertEqual(m['status'],'ok')
        self.assertLess(m['vo']['rmse_m'],1e-8)
        self.assertEqual(m['confirmed'],1)
        self.assertEqual(m['gps_cycles'][0]['gps_return_t'],3.)
        self.assertAlmostEqual(m['phases'][1]['ekf']['exit_m'],4.)
        self.assertAlmostEqual(m['phases'][1]['jump_out']['position_m'],4.)
        self.assertAlmostEqual(m['ekf']['exit_m'],0.)
        self.assertTrue((self.out/'report.html').exists())
        self.assertIn('test/report.html',analysis.summary(self.out.parent).read_text())

    def test_receipt_only(self):
        """@brief Вход VISO и выбор SRC3 не гарантируют применения в EKF."""
        self.msg.clear()
        m = self.analyze()
        self.assertEqual(m['confirmed'],0)
        self.assertEqual(m['status'],'partial')

    def test_control(self):
        """@brief В контроле нельзя показывать нулевую ошибку EKF."""
        self.meta.update(mode='control',high=[],scenario='</script><script>bad()')
        m = self.analyze()
        self.assertIsNone(m['ekf']['rmse_m'])
        self.assertEqual(m['ekf']['coverage'],0)
        self.assertNotIn(self.meta['scenario'],(self.out/'report.html').read_text())

    def test_gaps(self):
        """@brief Нельзя интерполировать через разрыв или выдавать старую точку за финиш."""
        a = np.array([[0.,4.],[1.,8.]])
        self.assertTrue(np.isnan(analysis._interp(a,np.array([.5]))[0,0]))
        err = np.where(self.t<3.,5.,np.nan)
        m = analysis._phase(self.t,err,0.,5.,self.t)
        self.assertIsNone(m['exit_m'])
        self.assertGreater(m['max_pause_s'],1.9)

    def test_no_gps_leak(self):
        """@brief Позиция после коррекции GPS не участвует в оценке до смены источника."""
        raw = np.array([[.9,3.,0.,1.,0.,0.],[1.,20.,0.,0.,0.,0.]])
        src = np.array([[.9,2],[1.,0]])
        g = analysis._positions(raw,np.array([True,True]),src,np.array([.95]))
        self.assertAlmostEqual(g[0,0],3.05)

if __name__ == '__main__':
    unittest.main()
