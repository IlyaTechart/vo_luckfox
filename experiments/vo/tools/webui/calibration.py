"""@file calibration.py
@brief Съёмка доски 10×7, расчёт внутренних параметров VEYE и сохранение профиля на ПК.
"""
import base64
import json
import math
from pathlib import Path
import re
import subprocess
from threading import Lock

import cv2
import numpy as np
from flask import Blueprint, jsonify, request, send_file

SIZE = (1920, 1080)
PATTERN = (9, 6)
MIN_VIEWS = 12


class CameraBusyError(ValueError):
    """@brief Для отдельного калибровочного снимка требуется свободная камера."""


def capture_board(root, host, ssh):
    """@brief Получить чистый кадр с платы. Исполняемый файл живёт в /tmp до конца вызова."""
    if not host:
        raise ValueError("Плата недоступна. Подключите USB или Wi-Fi.")
    binary = root / "build/calibration_frame"
    if not binary.is_file():
        raise ValueError("Сначала соберите программу на вкладке «Плата».")
    # У старых сборок vo ещё нет общей блокировки камеры. Проверяем владельца
    # на самой плате непосредственно перед запуском второго экземпляра Rockchip SDK.
    command = ('p=$(mktemp /tmp/vo-calibration.XXXXXX) || exit 1; '
               'trap \'rm -f "$p"\' EXIT; cat > "$p" && chmod 700 "$p" || exit 1; '
               'if pidof vo >/dev/null; then exit 2; fi; "$p"')
    with binary.open("rb") as source:
        reply = subprocess.run([*ssh, host, command], stdin=source, capture_output=True, timeout=20)
    reason = re.sub(r"\x1b\[[0-9;]*m", "", reply.stderr.decode(errors="replace")).strip()
    if reply.returncode == 2:
        raise CameraBusyError("Камера занята. Для записи нажмите «Полёт» → «Остановить запись», "
                              "для просмотра — «Плата» → «Остановить». Затем повторите снимок.")
    if reply.returncode or len(reply.stdout) != math.prod(SIZE):
        if "Address already in use" in reason and "RKSockServer" in reason:
            raise CameraBusyError("Служебный сокет Rockchip на плате занят. Завершите активный "
                                  "сеанс камеры и повторите снимок.")
        detail = reason.splitlines()[-1][:200] if reason else "Проверьте подключение камеры."
        raise ValueError("Плата не передала полный кадр. " + detail)
    return np.frombuffer(reply.stdout, np.uint8).reshape(SIZE[::-1])


def solve(views, square):
    """@brief Рассчитать матрицу камеры и дисторсию по углам, единицы масштаба — мм."""
    if len(views) < MIN_VIEWS:
        raise ValueError("Для расчёта нужны хотя бы 12 разных ракурсов.")
    grid = np.zeros((54, 3), np.float32)
    grid[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * square
    rms, matrix, dist, rotations, _, _, _, errors = cv2.calibrateCameraExtended(
        [grid] * len(views), views, SIZE, None, None, flags=cv2.CALIB_FIX_K3)
    if not all(np.isfinite(x).all() for x in (rms, matrix, dist, errors)) or rms > 1:
        raise ValueError("Ошибка проекции превышает 1 пиксель или расчёт неустойчив. Снимите чёткие ракурсы.")
    normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rotations])
    if not np.isfinite(normals).all() or min(np.ptp(normals[:, :2], axis=0)) < .25:
        raise ValueError("Добавьте ракурсы с наклоном вокруг обеих осей.")
    fx, fy = matrix[0, 0], matrix[1, 1]
    cx, cy = matrix[:2, 2]
    if min(fx, fy) <= 0 or not (0 < cx < SIZE[0] and 0 < cy < SIZE[1]):
        raise ValueError("Расчёт дал неправдоподобные параметры. Добавьте ракурсы у краёв кадра.")
    hfov = math.degrees(math.atan(cx/fx) + math.atan((SIZE[0]-cx)/fx))
    return dict(image_size_px=SIZE, square_mm=square, camera_matrix=matrix.tolist(),
                distortion=dist.ravel().tolist(), rms_px=rms, per_view_rms_px=errors.ravel().tolist(),
                pinhole_hfov_deg=hfov, vo_hfov_deg=math.degrees(2*math.atan(SIZE[0]/(2*fx))),
                views=len(views))


def thumbnail(gray, corners):
    """@brief Уменьшить только превью и отметить распознанные углы."""
    image = cv2.cvtColor(cv2.resize(gray, (768, 432), interpolation=cv2.INTER_AREA), cv2.COLOR_GRAY2BGR)
    if corners is not None:
        cv2.drawChessboardCorners(image, PATTERN, corners.reshape(-1, 1, 2)*.4, True)
    success, data = cv2.imencode(".jpg", image)
    return base64.b64encode(data).decode("ascii") if success else None


def routes(root, board_host, ssh):
    """@brief Создать API одной стендовой серии и сохранённого профиля для webui."""
    bp = Blueprint("calibration", __name__, url_prefix="/api/calibration")
    profile = Path(root) / "desktop/calibration/veye_calibration.json"
    lock = Lock()
    views = []
    square = scale = None

    def state():
        return dict(count=len(views), width_mm=square*10 if square else None,
                    scale=scale, saved=profile.is_file())

    @bp.get("")
    def info():
        with lock:
            return jsonify(state())

    @bp.get("/profile")
    def download():
        if not profile.is_file():
            return jsonify(ok=False, msg="Профиль ещё не рассчитан."), 404
        return send_file(profile, as_attachment=True, max_age=0)

    @bp.post("/<action>")
    def update(action):
        nonlocal square, scale
        if not lock.acquire(blocking=False):
            return jsonify(ok=False, msg="Идёт захват или расчёт."), 409
        try:
            if action == "reset":
                views.clear()
                square = scale = None
                return jsonify(ok=True, msg="Начата новая серия.", **state())
            if action == "solve":
                result = solve(views, square)
                if scale:
                    result["front_parallel_scale"] = scale
                profile.parent.mkdir(parents=True, exist_ok=True)
                tmp = profile.with_suffix(".tmp")
                tmp.write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
                tmp.replace(profile)
                return jsonify(ok=True, msg="Профиль сохранён.", result=result, **state())
            if action not in ("view", "scale"):
                return jsonify(ok=False, msg="Неизвестное действие."), 404
            width = float(request.form.get("width_mm") or "nan")
            if not 1 <= width <= 3000 or (square and not math.isclose(width, square*10)):
                raise ValueError("Введите ширину 10 клеток в мм. Она должна быть одинаковой для всей серии.")
            if action == "view" and len(views) >= 80:
                raise ValueError("Серия заполнена. Выполните расчёт.")
            upload = request.files.get("image")
            if upload is None:
                gray = capture_board(Path(root), board_host(), ssh)
            else:
                data = upload.stream.read(12*1024*1024+1)
                if not data or len(data) > 12*1024*1024:
                    raise ValueError("Нужен файл изображения до 12 МБ.")
                gray = cv2.imdecode(np.frombuffer(data, np.uint8),
                                    cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
            if gray is None or gray.shape[::-1] != SIZE:
                raise ValueError("Нужен исходный кадр VEYE 1920×1080.")
            found, corners = cv2.findChessboardCornersSB(gray, PATTERN)
            preview = thumbnail(gray, corners if found else None)
            if not found:
                return jsonify(ok=False, msg="Углы не найдены. Включите в кадр всю доску с белым полем.",
                               preview=preview, **state()), 422
            corners = corners.reshape(-1, 2)
            if action == "scale":
                board = corners.reshape(6, 9, 2)
                lengths = [np.median(np.linalg.norm(np.diff(board, axis=i), axis=2)) for i in (1, 0)]
                scale = dict(zip(("mm_per_px_along_board_width", "mm_per_px_along_board_height"),
                                 [float(width/10 / length) for length in lengths]))
                msg = "Масштаб на этой дистанции измерен."
            else:
                for old in views:
                    if min(np.linalg.norm(corners-order, axis=1).mean() for order in (old, old[::-1])) < SIZE[0]*5/320:
                        return jsonify(ok=False, msg="Такой ракурс уже есть. Сместите или наклоните доску.",
                                       preview=preview, **state()), 422
                views.append(corners)
                msg = "Ракурс добавлен."
            square = width / 10
            return jsonify(ok=True, msg=msg, preview=preview, **state())
        except CameraBusyError as err:
            return jsonify(ok=False, msg=str(err)), 409
        except subprocess.TimeoutExpired:
            return jsonify(ok=False, msg="Истекло время ожидания кадра от платы."), 504
        except (ValueError, OSError, cv2.error) as err:
            return jsonify(ok=False, msg=str(err)), 400
        finally:
            lock.release()

    return bp
