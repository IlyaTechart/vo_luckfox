"""@file test_scene.py
@brief Сквозная проверка от яркости Full HD до приращений FRD. После build.sh запустить unittest discover.
"""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]  ##< Папка стенда.


class TestScene(unittest.TestCase):
    """@brief Отдельная траектория не использует GPS и записи полётов."""

    def test_body(self):
        """@brief Покой, 7,2 м вперёд, 7,2 м вправо, поворот на 0,4 рад и потеря лазера."""
        with TemporaryDirectory(dir=ROOT) as tmp:
            path = Path(tmp)
            with (path/'frames.y12p').open('wb') as output, subprocess.Popen(
                    [ROOT/'build/test_scene'],cwd=path,stdout=subprocess.PIPE) as scene:
                subprocess.run([ROOT/'build-reference/vo_replay','--pack-128-center'],
                               stdin=scene.stdout,stdout=output,check=True,timeout=60)
                self.assertEqual(scene.wait(timeout=5),0)
            subprocess.run([ROOT/'build/vo_pc',ROOT.parent/'vo/vo.cfg','frames.y12p','control',
                            '0','11','absolute'],cwd=path,check=True,timeout=15)
            steps = np.loadtxt(path/'delta.csv',skiprows=1,delimiter=',')
            track = np.loadtxt(path/'frames.csv',skiprows=1,delimiter=',',usecols=(3,4))
            self.assertEqual(len(track),260)
            np.testing.assert_allclose(track[28],[0,0],atol=.01)
            np.testing.assert_allclose(track[-1],[7.2,7.2],atol=.12)
            forward = steps[(steps[:,0]>1.5)&(steps[:,0]<3.5)]
            right = steps[(steps[:,0]>4)&(steps[:,0]<5.9)]
            for section, expected in [(forward,[3,0,0]),(right,[0,3,0])]:
                self.assertGreater(len(section),10)
                np.testing.assert_allclose(section[:,2:5].sum(axis=0)/section[:,1].sum(),
                                           expected,atol=.12)
            self.assertAlmostEqual(steps[:,9].sum(),.4,delta=.01)
            self.assertGreaterEqual(steps[-1,0],8.)
            self.assertLess(steps[-1,0],8.4)
            self.assertFalse(steps[:,6].any())
