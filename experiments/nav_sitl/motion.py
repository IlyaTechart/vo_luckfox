"""@file motion.py
@brief Модель движения из архивного опорного маршрута для ArduCopter JSON.
После prepare.prepare вызвать state = load(out), затем state(t_video_s).
"""
import json
import math
from pathlib import Path
import numpy as np


def _smooth(t, x, u, sigma):
    """@brief Восстановить плавное движение, ограничив шум дифференцирования GPS.
    @param t Время записи. @param x Ряд измерений. @param u Равномерная шкала.
    @param sigma Ширина фильтра в секундах. @return Массив оценок на сетке u.
    """
    valid = np.isfinite(x)
    values = np.interp(u, t[valid], x[valid])
    width = sigma / (u[1] - u[0])
    size = math.ceil(4 * width)
    kernel = np.exp(-.5 * (np.arange(-size, size + 1) / width)**2)
    return np.convolve(np.pad(values, size, mode="edge"), kernel / kernel.sum(), mode="valid")


def _ramp(data, u, start):
    """@brief Ввести измеренные скорости плавно при старте с середины.
    @param data Траектория. @param u Время. @param start Начало движения.
    @return Траектория с неподвижными краями и исходными точками в середине.
    """
    # Весим приращения. За пределами участков разгона и торможения путь неизменен.
    x = np.clip(np.minimum(u - start, u[-1] - u) / 2., 0., 1.)
    w = x**3 * (10 - 15*x + 6*x*x)
    ds = np.diff(data) * .5 * (w[:-1] + w[1:])
    k = min(len(u) - 1, int(np.searchsorted(u, start + 2.)))
    return np.r_[data[k] - np.cumsum(ds[:k][::-1])[::-1], data[k], data[k] + np.cumsum(ds[k:])]


def load(out: Path, start=0.):
    """@brief Сформировать согласованные положение, ориентацию и синтетическую IMU.
    @param out Каталог таблиц prepare. @param start Начало с неподвижным прогревом, с видео.
    @return Функция состояния в осях NED и FRD. Исторический GPS используется только
    как опорная геометрия модели. Внутри VO этот модуль не вызывается.
    """
    out = Path(out)
    info = json.loads((out / "inputs.json").read_text())
    t, roll, pitch, yaw, height = np.loadtxt(out / "camera.csv", delimiter=",",
        skiprows=1, usecols=(1, 2, 3, 4, 5), unpack=True)
    gt, north, east = np.loadtxt(out / "gps.csv", delimiter=",", skiprows=1, unpack=True)
    if not 0 <= start < t[-1]:
        raise ValueError("Начало модели вне шкалы камеры")
    # Частые отсчёты нужны для дифференцирования и быстрой подачи в SITL.
    # Высокочастотная вибрация реальной IMU в такой модели отсутствует.
    dt = .01
    u = np.arange(start, t[-1] + dt, dt)
    if len(u) < 4:
        raise ValueError("Не хватает данных для движения")
    n, e = (_ramp(_smooth(gt, x, u, .38), u, start) for x in (north, east))
    d = _ramp(_smooth(t, info["h0"] - height, u, .38), u, start)
    angles = []
    for x in (roll, pitch, yaw):
        valid = np.isfinite(x)
        x[valid] = np.unwrap(x[valid])
        angles.append(_ramp(_smooth(t, x, u, .045), u, start))
    phi, theta, psi = angles
    # Производные Эйлера преобразуем в гироскоп в связанных осях.
    sr, cr = np.sin(phi), np.cos(phi)
    sp, cp = np.sin(theta), np.cos(theta)
    sy, cy = np.sin(psi), np.cos(psi)
    dr, dp, dy = np.gradient(angles, dt, axis=1)
    gyro = [dr - sp*dy, cr*dp + sr*cp*dy, -sr*dp + cr*cp*dy]
    velocity = np.gradient([n,e,d], dt, axis=1)
    ax, ay, az = np.gradient(velocity, dt, axis=1)
    az -= 9.80665
    # Удельная сила в FRD равна R(body→NED)ᵀ · (a_NED − g_NED).
    f = cy*ax + sy*ay
    r = -sy*ax + cy*ay
    z = sp*f + cp*az
    accel = [cp*f - sp*az, cr*r + sr*z, -sr*r + cr*z]
    # Интерполировать следует до перехода через ±π.
    states = np.column_stack([n, e, d, *velocity, phi, theta, angles[2], *gyro, *accel])
    if not np.isfinite(states).all():
        raise ValueError("Неконечное значение модели движения")
    def state(t):
        """@brief Отсчёт JSON. @param t Время видео, с. @return Поля без timestamp."""
        index = max(0., min(len(u) - 1., (t - start) / dt))
        i = min(int(index), len(u)-2)
        a = (states[i] + (index-i) * (states[i+1]-states[i])).tolist()
        a[8] = math.remainder(a[8], 2*math.pi)
        if t <= start or t >= u[-1]:
            # При прогреве модель лежит на месте с исходным наклоном.
            a[3:6] = a[9:12] = [0.,0.,0.]
            a[12:15] = [9.80665*math.sin(a[7]), -9.80665*math.sin(a[6])*math.cos(a[7]),
                        -9.80665*math.cos(a[6])*math.cos(a[7])]
        return dict(position=a[:3], velocity=a[3:6], attitude=a[6:9],
                    imu=dict(gyro=a[9:12], accel_body=a[12:]))
    return state


def compare_imu(out: Path):
    """@brief Оценить расхождение синтетических и записанных IMU на активном интервале.
    @param out Подготовленная запись. @return Число отсчётов и покомпонентные RMSE в СИ.
    """
    out = Path(out)
    info = json.loads((out / "inputs.json").read_text())
    imu = np.loadtxt(out / "imu.csv", delimiter=",", skiprows=1)
    imu = imu[(imu[:,0] >= info["start"]) & (imu[:,0] <= info["end"])]
    if not len(imu):
        raise ValueError("Нет инерциальных отсчётов для сверки")
    f = load(out)
    predicted = [f(t)["imu"] for t in imu[:,0]]
    diff = np.array([p["gyro"] + p["accel_body"] for p in predicted]) - imu[:,1:]
    rmse = np.sqrt(np.mean(diff**2, axis=0)).tolist()
    return dict(count=len(imu), gyro_rmse_rad_s=rmse[:3], accel_rmse_m_s2=rmse[3:])
