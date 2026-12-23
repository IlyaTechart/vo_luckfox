"""@file test_inputs.py
@brief Запуск из корня проекта через tools/webui/.venv/bin/python -B experiments/nav_sitl/tests/test_inputs.py.
"""
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import numpy as np

HERE = Path(__file__).resolve().parents[1]  ##< Стенд.
sys.path.insert(0, str(HERE))
import motion
from prepare import BASE, prepare


class TestInputs(unittest.TestCase):
    """@brief Проверки шкалы времени и кинематических соотношений на ПК."""

    def test_readonly(self):
        """@brief Проверка перед созданием файлов."""
        with self.assertRaises(ValueError):
            prepare("10", BASE)

    def test_synthetic(self):
        """@brief Равномерное ускорение в направлении востока с поворотом через ±π."""
        with TemporaryDirectory(dir=HERE) as tmp:
            out = Path(tmp)
            (out / "inputs.json").write_text('{"h0": 0.3}')
            t = np.arange(251) * .04
            z = t * 0
            yaw = (t*.5 + 1 + np.pi) % (2*np.pi) - np.pi
            np.savetxt(out / "camera.csv", np.column_stack([np.arange(len(t)), t, z,z,yaw,z+.3,z]),
                       delimiter=",", header="frame,t,roll,pitch,yaw,fc_m,epoch")
            np.savetxt(out / "gps.csv", np.column_stack([t,z,t*t/2]), delimiter=",", header="t,n,e")
            f = motion.load(out)
            s = f(5)
            np.testing.assert_allclose(s["velocity"], [0,5,0], atol=.001)
            np.testing.assert_allclose(s["imu"]["gyro"], [0,0,.5], atol=1e-4)
            np.testing.assert_allclose(s["imu"]["accel_body"],
                                       [math.sin(3.5), math.cos(3.5), -9.80665], atol=.002)

    @unittest.skipUnless(BASE.is_dir(), "В рабочей копии отсутствует видеоархив")
    def test_flights(self):
        """@brief Интеграционная проверка пяти оригиналов и физических единиц без подключения к приборам."""
        expected = {"022": (13069,2580), "023": (7611,6437), "04": (12663,11110),
                    "10": (20222,14215), "16": (18854,18845)}
        for key, counts in expected.items():
            with self.subTest(key=key), TemporaryDirectory(dir=HERE) as tmp:
                out = Path(tmp)
                meta = prepare(key, out)
                self.assertEqual(meta, json.loads((out / "inputs.json").read_text()))
                cov = meta["coverage"]
                self.assertEqual((cov["camera"]["count"], cov["gyro"]["count"]), counts)
                for item in cov.values():
                    self.assertLessEqual(item["begin"], meta["start"])
                    self.assertGreaterEqual(item["end"], meta["end"])
                cam = np.loadtxt(out / "camera.csv", delimiter=",", skiprows=1)
                self.assertEqual(cam[0,1], 0)
                self.assertTrue(np.all(np.diff(cam[:,:2],axis=0) > 0))
                self.assertTrue(np.isfinite(cam[(cam[:,1]>=meta["start"]) & (cam[:,1]<=meta["end"])]).all())
                gps = np.loadtxt(out / "gps.csv", delimiter=",", skiprows=1)
                self.assertTrue(np.all(gps[0,1:] == 0))
                self.assertTrue(np.all(np.diff(gps[:,0])>0))
                t = meta["start"]
                f = motion.load(out,start=t)
                self.assertEqual(f(t-1), f(t))
                self.assertEqual(f(t)["velocity"], [0.,0.,0.])
                self.assertAlmostEqual(math.hypot(*f(t)["imu"]["accel_body"]),9.80665)
                s = t+4
                diff = (np.array(f(s+.01)["position"]) - f(s-.01)["position"]) / .02
                np.testing.assert_allclose(diff,f(s)["velocity"],atol=1e-6)
                diag = motion.compare_imu(out)
                self.assertTrue(0 < diag["count"] <= counts[1])
                self.assertTrue(np.isfinite(diag["gyro_rmse_rad_s"] + diag["accel_rmse_m_s2"]).all())
                print(key, diag)


if __name__ == "__main__":
    unittest.main()
