"""@file calibration.py
@brief Съёмка доски 10×7, расчёт внутренних параметров выбранной камеры и сохранение профиля на ПК.
"""
from dataclasses import dataclass, field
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


CAMERA_KEYS = {"imx462": "-cam-hfov", "imx290": "-cam-hfov-imx290"}


def configured_camera(text):
    """@brief Прочитать последний ключ камеры. В старых конфигурациях использовалась VEYE."""
    models = re.findall(r"^[ \t]*--?camera[ \t]+([^#\s]+)", text, re.M)
    model = models[-1] if models else "imx462"
    if model not in CAMERA_KEYS:
        raise ValueError("Неизвестная камера в vo.cfg.")
    return model


@dataclass
class Series:
    """@brief Ракурсы и измерение масштаба, принадлежащие одной камере."""
    views: list = field(default_factory=list)
    square: float = None
    scale: dict = None


def capture_board(root, host, ssh, model):
    """@brief Получить чистый кадр с платы. Исполняемый файл живёт в /tmp до конца вызова."""
    if not host:
        raise ValueError("Плата недоступна. Подключите USB или Wi-Fi.")
    binary = root / "build/calibration_frame"
    if not binary.is_file():
        raise ValueError("Сначала соберите программу на вкладке «Плата».")
    # У старых сборок vo ещё нет общей блокировки камеры. Проверяем владельца
    # на самой плате непосредственно перед запуском второго экземпляра Rockchip SDK.
    driver = {"imx290": "imx290/4-001a", "imx462": "veyecam2m/4-003b"}[model]
    command = (f'[ -e /sys/bus/i2c/drivers/{driver} ] || exit 3; '
               'p=$(mktemp /tmp/vo-calibration.XXXXXX) || exit 1; '
               'trap \'rm -f "$p"\' EXIT; cat > "$p" && chmod 700 "$p" || exit 1; '
               'if pidof vo >/dev/null; then exit 2; fi; "$p"')
    with binary.open("rb") as source:
        reply = subprocess.run([*ssh, host, command], stdin=source, capture_output=True, timeout=20)
    reason = re.sub(r"\x1b\[[0-9;]*m", "", reply.stderr.decode(errors="replace")).strip()
    if reply.returncode == 3:
        raise ValueError("Драйвер на плате не соответствует камере в локальном vo.cfg. Проверьте профиль и загрузку платы.")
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


def line_rms(corners):
    """@brief Измерить прямолинейность рядов и столбцов шахматной доски.
    @param corners Координаты всех внутренних углов в исходном разрешении.
    @return RMS перпендикулярных расстояний до прямых в пикселях.
    """
    grid = corners.reshape(PATTERN[1], PATTERN[0], 2)
    squared = 0.
    for line in [*grid, *grid.transpose(1, 0, 2)]:
        centered = line - line.mean(axis=0)
        # Меньшее сингулярное число даёт суммарное поперечное отклонение в квадратуре.
        squared += np.linalg.svd(centered, compute_uv=False)[-1] ** 2
    return float(np.sqrt(squared / (2 * grid.shape[0] * grid.shape[1])))


def check_distortion(gray, corners, profile):
    """@brief Сравнить геометрию одного ракурса по сохранённому профилю камеры.
    @param gray Исходный кадр яркости. @param corners Распознанные углы доски.
    @param profile Матрица камеры и коэффициенты OpenCV.
    @return Два превью и показатели в пикселях исходного разрешения.
    """
    matrix = np.asarray(profile["camera_matrix"], np.float64)
    dist = np.asarray(profile["distortion"], np.float64)
    # Одинаковая матрица на выходе сохраняет фокус и главную точку при сравнении.
    corrected = cv2.undistort(gray, matrix, dist, None, matrix)
    ideal = cv2.undistortPointsIter(corners, matrix, dist, None, matrix,
                                    (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-8))
    return dict(before=thumbnail(gray, None), after=thumbnail(corrected, None),
                max_shift_px=float(np.linalg.norm(ideal-corners, axis=2).max()),
                line_rms_before_px=line_rms(corners), line_rms_after_px=line_rms(ideal))


def routes(root, board_host, ssh, apply_profile=None):
    """@brief Создать API одной стендовой серии и сохранённого профиля для webui."""
    bp = Blueprint("calibration", __name__, url_prefix="/api/calibration")
    root = Path(root)
    directory = root / "desktop/calibration"
    lock = Lock()
    series = {model: Series() for model in CAMERA_KEYS}

    def selected():
        """@brief Камера из рабочего vo.cfg; только известные профили имеют файлы."""
        config = root / "vo.cfg"
        return configured_camera(config.read_text() if config.exists() else "")

    def state(model):
        """@brief Состояние серии выбранной камеры для вкладки."""
        current = series[model]
        return dict(camera=model, count=len(current.views), width_mm=current.square*10 if current.square else None,
                    scale=current.scale, saved=(directory / (model + ".json")).is_file())

    @bp.get("")
    def info():
        with lock:
            try:
                return jsonify(state(selected()))
            except (OSError, ValueError) as err:
                return jsonify(ok=False, msg=str(err)), 400

    @bp.get("/profile")
    def download():
        try:
            model = request.args.get("camera") or selected()
            if model not in CAMERA_KEYS:
                raise ValueError("Неизвестный профиль камеры.")
            profile = directory / (model + ".json")
            if not profile.is_file():
                return jsonify(ok=False, msg="Профиль ещё не рассчитан."), 404
            return send_file(profile, as_attachment=True, max_age=0)
        except (ValueError, OSError) as err:
            return jsonify(ok=False, msg=str(err)), 400

    @bp.post("/<action>")
    def update(action):
        if not lock.acquire(blocking=False):
            return jsonify(ok=False, msg="Идёт захват или расчёт."), 409
        try:
            model = selected()
            if request.form.get("camera", model) != model:
                return jsonify(ok=False, msg="Выбранная камера изменилась. Обновите вкладку."), 409
            current = series[model]
            views, square, scale = current.views, current.square, current.scale
            profile = directory / (model + ".json")
            if action == "apply":
                result = json.loads(profile.read_text(encoding="utf-8"))
                if result.get("camera") != model or apply_profile is None:
                    raise ValueError("Профиль не соответствует выбранной камере.")
                apply_profile(model, result)
                return jsonify(ok=True, msg=f"Для {model.upper()} сохранён {CAMERA_KEYS[model]} "
                               f"{result['vo_hfov_deg']:.5f}° и профиль дисторсии KLT. Для платы отправьте vo.cfg через вкладку «Плата».")
            if action == "reset":
                views.clear()
                current.square = current.scale = None
                return jsonify(ok=True, msg="Начата новая серия.", **state(model))
            if action == "solve":
                result = dict(camera=model, **solve(views, square))
                if scale:
                    result["front_parallel_scale"] = scale
                profile.parent.mkdir(parents=True, exist_ok=True)
                tmp = profile.with_suffix(".tmp")
                tmp.write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
                tmp.replace(profile)
                return jsonify(ok=True, msg="Профиль сохранён.", result=result, **state(model))
            if action not in ("view", "scale", "check"):
                return jsonify(ok=False, msg="Неизвестное действие."), 404
            if action == "check":
                if not profile.is_file():
                    raise ValueError("Для проверки сначала рассчитайте и сохраните профиль камеры.")
                saved = json.loads(profile.read_text(encoding="utf-8"))
                if saved.get("camera") != model or tuple(saved["image_size_px"]) != SIZE:
                    raise ValueError("Профиль не соответствует выбранной камере или размеру кадра.")
            else:
                width = float(request.form.get("width_mm") or "nan")
                if not 1 <= width <= 3000 or (square and not math.isclose(width, square*10)):
                    raise ValueError("Введите ширину 10 клеток в мм. Она должна быть одинаковой для всей серии.")
            if action == "view" and len(views) >= 80:
                raise ValueError("Серия заполнена. Выполните расчёт.")
            upload = request.files.get("image")
            if upload is None:
                gray = capture_board(root, board_host(), ssh, model)
            else:
                data = upload.stream.read(12*1024*1024+1)
                if not data or len(data) > 12*1024*1024:
                    raise ValueError("Нужен файл изображения до 12 МБ.")
                gray = cv2.imdecode(np.frombuffer(data, np.uint8),
                                    cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION)
            if gray is None or gray.shape[::-1] != SIZE:
                raise ValueError("Нужен исходный кадр камеры 1920×1080.")
            found, corners = cv2.findChessboardCornersSB(gray, PATTERN)
            if found and action == "check":
                return jsonify(ok=True, msg="Контрольный ракурс обработан.",
                               comparison=check_distortion(gray, corners, saved), **state(model))
            preview = thumbnail(gray, corners if found else None)
            if not found:
                return jsonify(ok=False, msg="Углы не найдены. Включите в кадр всю доску с белым полем.",
                               preview=preview, **state(model)), 422
            corners = corners.reshape(-1, 2)
            if action == "scale":
                board = corners.reshape(6, 9, 2)
                lengths = [np.median(np.linalg.norm(np.diff(board, axis=i), axis=2)) for i in (1, 0)]
                current.scale = dict(zip(("mm_per_px_along_board_width", "mm_per_px_along_board_height"),
                                 [float(width/10 / length) for length in lengths]))
                msg = "Масштаб на этой дистанции измерен."
            else:
                for old in views:
                    if min(np.linalg.norm(corners-order, axis=1).mean() for order in (old, old[::-1])) < SIZE[0]*5/320:
                        return jsonify(ok=False, msg="Такой ракурс уже есть. Сместите или наклоните доску.",
                                       preview=preview, **state(model)), 422
                views.append(corners)
                msg = "Ракурс добавлен."
            current.square = width / 10
            return jsonify(ok=True, msg=msg, preview=preview, **state(model))
        except CameraBusyError as err:
            return jsonify(ok=False, msg=str(err)), 409
        except subprocess.TimeoutExpired:
            return jsonify(ok=False, msg="Истекло время ожидания кадра от платы."), 504
        except (ValueError, OSError, cv2.error) as err:
            return jsonify(ok=False, msg=str(err)), 400
        finally:
            lock.release()

    return bp
