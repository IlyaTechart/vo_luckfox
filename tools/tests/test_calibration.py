"""@file test_calibration.py
@brief Сквозная проверка захвата углов и профиля на доске с известной оптикой, без платы.
"""
import base64
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from flask import Flask

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "webui"))
from calibration import SIZE, routes, solve


def image_for_pose(index):
    """@brief Отрисовать плоскую доску для известной матрицы камеры и разных наклонов."""
    cell = 50
    board = np.full((9*cell, 12*cell), 255, np.uint8)
    for y in range(7):
        for x in range(y % 2, 10, 2):
            board[(y+1)*cell:(y+2)*cell, (x+1)*cell:(x+2)*cell] = 0
    pose = np.array([(-.29, .05, .30)[index % 3], (-.36, .28)[index % 2], .025*index])
    translation = np.array([(-65, 0, 50, 74)[index % 4], (-36, 0, 38)[index % 3], 1200+35.*index])
    target = np.float32([[-144,-108,0],[144,-108,0],[144,108,0],[-144,108,0]])
    matrix = np.float64([[5150,0,960],[0,5180,540],[0,0,1]])
    dst = cv2.projectPoints(target, pose, translation, matrix, None)[0].reshape(4,2)
    src = np.float32([[0,0],[600,0],[600,450],[0,450]])
    gray = cv2.warpPerspective(board, cv2.getPerspectiveTransform(src,dst), SIZE, borderValue=165)
    return gray


class CalibrationTest(unittest.TestCase):
    def test_distorted_control_view(self):
        """@brief Проверить коррекцию отдельного снимка без добавления его в серию."""
        matrix = np.float64([[1200, 0, 960], [0, 1200, 540], [0, 0, 1]])
        dist = np.float64([-.30, .10, .001, -.001, 0])
        # Сэмплируем идеальный кадр по лучам входных пикселей и получаем искривлённые ряды.
        pixels = np.indices(SIZE[::-1], np.float32)[::-1].transpose(1, 2, 0).copy()
        coords = cv2.undistortPointsIter(pixels.reshape(-1, 1, 2), matrix, dist, None, matrix,
                                         (cv2.TERM_CRITERIA_COUNT, 15, 0)).reshape(pixels.shape)
        gray = cv2.remap(image_for_pose(1), coords, None, cv2.INTER_LINEAR, borderValue=165)
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            directory = root / "desktop/calibration"
            directory.mkdir(parents=True)
            profile = directory / "imx290.json"
            profile.write_text(json.dumps(dict(camera="imx290", image_size_px=SIZE,
                                               camera_matrix=matrix.tolist(), distortion=dist.tolist())))
            (root / "vo.cfg").write_text("-camera imx290\n")
            app = Flask(__name__)
            app.register_blueprint(routes(root, lambda: None, []))
            client = app.test_client()
            upload = io.BytesIO(cv2.imencode(".png", gray)[1].tobytes())
            response = client.post("/api/calibration/check", data={"image": (upload, "board.png")})
            self.assertEqual(response.status_code, 200, response.json.get("msg"))
            check = response.json["comparison"]
            self.assertTrue(check["before"] and check["after"] and check["before"] != check["after"])
            self.assertGreater(check["max_shift_px"], 5)
            self.assertLess(check["line_rms_after_px"], check["line_rms_before_px"] * .4)
            self.assertEqual(response.json["count"], 0)
            self.assertIsNone(response.json["width_mm"])

    def test_series(self):
        with tempfile.TemporaryDirectory() as name:
            app = Flask(__name__)
            app.register_blueprint(routes(name, lambda: None, []))
            client = app.test_client()
            def submit(action, gray):
                data = cv2.imencode(".png", gray)[1].tobytes()
                return client.post("/api/calibration/"+action, data=dict(width_mm="240", image=(io.BytesIO(data), "frame.png")))
            self.assertEqual(client.post("/api/calibration/solve").status_code, 400)
            self.assertEqual(submit("view", np.zeros((24,32), np.uint8)).status_code, 400)
            self.assertEqual(client.post("/api/calibration/view", data={"width_mm":"240"}).status_code, 400)
            for i in range(12):
                gray = image_for_pose(i)
                if i == 0:
                    # Проверить и получение свежего кадра через адаптер платы.
                    with patch("calibration.capture_board", return_value=gray):
                        r = client.post("/api/calibration/view", data={"width_mm":"240"})
                    self.assertEqual(submit("view", gray).status_code, 422)
                    self.assertTrue(submit("scale", gray).json["scale"])
                else:
                    r = submit("view", gray)
                self.assertEqual(r.status_code, 200, r.json.get("msg"))
                self.assertEqual(r.json["count"], i+1)
            result = client.post("/api/calibration/solve")
            self.assertEqual(result.status_code, 200, result.json.get("msg"))
            profile = result.json["result"]
            self.assertLess(abs(profile["camera_matrix"][0][0]-5150), 65)
            self.assertLess(abs(profile["camera_matrix"][1][1]-5180), 65)
            self.assertLess(profile["rms_px"], .5)
            self.assertEqual(len(profile["per_view_rms_px"]), 12)
            self.assertIn("front_parallel_scale", profile)
            config = Path(name) / "vo.cfg"
            config.write_text("-camera imx290\n")
            other = client.get("/api/calibration").json
            self.assertEqual((other["camera"], other["count"], other["saved"]), ("imx290", 0, False))
            self.assertEqual(client.post("/api/calibration/apply", data={"camera":"imx462"}).status_code, 409)
            self.assertEqual(client.get("/api/calibration/profile").status_code, 404)
            with client.get("/api/calibration/profile?camera=imx462") as archived:
                self.assertEqual(archived.json, profile)
            config.write_text("-camera imx462\n")
            self.assertEqual(client.get("/api/calibration").json["count"], 12)
            self.assertTrue(client.post("/api/calibration/reset").json["saved"])
            with client.get("/api/calibration/profile") as response:
                self.assertEqual(response.json, profile)

    def test_live_shutter_uses_displayed_frame(self):
        """@brief Сохранить показанный кадр после прихода следующего, проверить галерею и сброс."""
        with tempfile.TemporaryDirectory() as name:
            app = Flask(__name__)
            app.register_blueprint(routes(name, lambda: "test", []))
            client = app.test_client()
            def frames():
                yield np.full(SIZE[::-1], 160, np.uint8)
                for i in range(12):
                    yield image_for_pose(i)
            with patch("calibration.live_frames", return_value=frames()):
                with client.get("/api/calibration/live?camera=imx462", buffered=False) as stream:
                    packets = [json.loads(line) for line in stream.response]
            self.assertIsNone(packets[0]["frame"])
            def save(frame):
                return client.post("/api/calibration/view", data=dict(frame=frame, width_mm=240))
            for i, packet in enumerate(packets[1:], 1):
                result = save(packet["frame"])
                self.assertEqual(result.status_code, 200, result.json)
                self.assertEqual(result.json["count"], i)
                self.assertEqual(result.json["preview"], packet["preview"])
                url = "/api/calibration/photo/imx462/" + result.json["photos"][-1]
                self.assertEqual(client.get(url).data, base64.b64decode(packet["preview"]))
                raw = client.get(url + "/original").data
                gray = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_GRAYSCALE)
                np.testing.assert_array_equal(gray, image_for_pose(i-1))
            self.assertEqual(save(packets[-1]["frame"]).status_code, 422)
            self.assertEqual(client.post("/api/calibration/solve").json["result"]["views"], 12)
            self.assertEqual(client.post("/api/calibration/reset").json["photos"], [])
            self.assertEqual(client.get(url).status_code, 404)
            self.assertEqual(save(packets[-1]["frame"]).status_code, 409)

    def test_parallel_views_rejected(self):
        obj = np.zeros((54,3), np.float32)
        obj[:,:2] = np.mgrid[:9,:6].T.reshape(-1,2)*24
        matrix = np.float64([[5150,0,960],[0,5180,540],[0,0,1]])
        # Малые изменения ориентации хорошо воспроизводят углы, но плохо определяют фокус.
        views = [cv2.projectPoints(obj, np.float64([.02+i*.001,.02-i*.002,0]),
                    np.float64([-90+i,-50,1400+i*5]), matrix, None)[0] for i in range(12)]
        with self.assertRaises(ValueError):
            solve(views, 24)


if __name__ == "__main__":
    unittest.main()
