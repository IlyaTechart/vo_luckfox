"""@file phase_circle.py
@brief Синтетическая окружность и наклон на месте через штатный desktop/build/vo_replay.
Из корня проекта запустить tools/webui/.venv/bin/python desktop/phase_circle.py ПАПКА_ВЫВОДА.
Скорость задаётся метками экспозиции. Сырые кадры не сохраняются.
"""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]  # ///< Корень проекта.
H, R, V, FPS = 40., 100., 15., 25  # ///< Высота, радиус, скорость и частота.
CASES = {  # ///< Крен и тангаж в градусах. Положительный крен направлен внутрь правой дуги.
    'level': (0, 0), 'inside': (20, 0), 'outside': (-20, 0),
    'pitch': (0, -20), 'bank': (math.degrees(math.atan(V*V/(R*9.81))), -18),
    'other': (-13, -18), 'roll_stop': (20, 0), 'pitch_stop': (0, -20)
}


def rays():
    """@brief Независимо обратить дисторсию IMX290 для центров пикселей.
    @return Лучи камеры с единичной глубиной, представленные парой x и y.
    """
    options = dict(line.split()[:2] for line in (ROOT/'vo.cfg').read_text().splitlines()
                   if line.startswith('-'))
    assert options['-camera'] == 'imx290' and options['-phase-width'] == '64'
    fx, fy, cx, cy, *d = map(float, options['-klt-lens-imx290'].split(','))
    k = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
    px = np.indices((1080, 1920), dtype=np.float32)[::-1].transpose(1, 2, 0).copy()
    uv = cv2.undistortPointsIter(px.reshape(-1, 1, 2), k, np.array(d), None, None,
                                (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 60, 1e-7))
    # Проверяем сходимость инверсии вплоть до углов кадра.
    test = uv.reshape(-1, 2)[::353]
    back = cv2.projectPoints(np.column_stack((test, np.ones(len(test)))), np.zeros(3),
                             np.zeros(3), k, np.array(d))[0].reshape(-1, 2)
    residual = np.linalg.norm(back - px.reshape(-1, 2)[::353], axis=1).max()
    if residual > .002:
        raise ValueError(f'Обратная проекция объектива, ошибка {residual} px')
    return uv.reshape(px.shape)


def texture(seed):
    """@brief Создать воспроизводимый рельеф яркости на плоскости с масштабами 0,25–8 м.
    @param seed Номер текстуры. @return Монохромная карта 512×512 м, 8 пикселей на метр.
    """
    rng = np.random.default_rng(seed)
    surface = np.zeros((4096, 4096), np.float32)
    for n, weight in [(64, 14), (180, 24), (480, 25), (1100, 16), (2048, 8)]:
        surface += weight*cv2.resize(rng.standard_normal((n, n), dtype=np.float32),
                                     surface.shape, interpolation=cv2.INTER_CUBIC)
    # Не создаём ложных насыщенных пятен для детектора лазера.
    return np.clip(surface+113, 16, 207).astype(np.uint8)


def schedule(case):
    """@brief Задать реальную позу и IMU в осях корпуса вперёд, вправо, вниз.
    @param case Название опыта. @return Массив времени, углов, траектории и пересечения оси с землёй.
    """
    hold = case.endswith('_stop')
    steps = 8*FPS if hold else round(math.tau*R*FPS/V)
    t = np.arange(steps+1)/FPS
    roll, pitch = np.radians(CASES[case])
    # На месте за 3 с наклоняемся, удерживаем 1 с, возвращаемся и ждём 1 с.
    envelope = .5-.5*np.cos(np.pi*np.clip(np.minimum(t, 7-t)/3, 0, 1)) if hold else np.ones_like(t)
    roll, pitch = roll*envelope, pitch*envelope
    yaw = t*(0. if hold else V/R)
    c, s = np.cos(yaw), np.sin(yaw)
    east, north = R*(1-c), R*s
    right = -H*np.tan(roll)/np.cos(pitch)
    forward = H*np.tan(pitch)
    return np.column_stack((t, roll, pitch, yaw, east, north, east+c*right+s*forward,
                            north-s*right+c*forward, H/(np.cos(roll)*np.cos(pitch))))


def image(uv, ground, pose):
    """@brief Пересечь луч каждого пикселя с плоскостью земли и взять яркость.
    @param uv Лучи после независимого обращения модели объектива.
    @param ground Карта яркости. @param pose Строка расписания. @return Кадр Y 1920×1080.
    """
    _, roll, pitch, yaw, east, north = pose[:6]
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    c, s = math.cos(yaw), math.sin(yaw)
    # Столбцы — оси камеры вправо, вниз по изображению и вдоль луча.
    right = np.array([cr, 0., -sr])
    forward = np.array([sr*sp, -cp, cr*sp])
    down = np.array([sr*cp, sp, cr*cp])
    mat = np.array([8*H*(c*right+s*forward)+(2048+8*(east-R))*down,
                    8*H*(s*right-c*forward)+(2048-8*north)*down, down])
    mapping = cv2.perspectiveTransform(uv, mat)
    return cv2.remap(ground, mapping, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)


def inputs(folder, poses):
    """@brief Подготовить идеальные показания без передачи истинных координат в VO.
    @param folder Папка опыта. @param poses Массив движения. @return Ничего.
    """
    np.savetxt(folder/'truth.csv', poses, delimiter=',', fmt='%.10f',
               header='t,roll,pitch,yaw,east,north,axis_e,axis_n,slant', comments='')
    # Для чистого сравнения выбираем готовую высоту через вход fc_m.
    # Наклонная дальность здесь намеренно не проектируется вторично.
    (folder/'none.txt').write_text('')
    with ExitStack() as stack:
        height = [stack.enter_context((folder/(k+'.txt')).open('w')) for k in ('H', 'L')]
        gyro = stack.enter_context((folder/'gyro.txt').open('w'))
        laser = stack.enter_context((folder/'laser.txt').open('w'))
        for i, row in enumerate(poses):
            t, roll, pitch, yaw = row[:4]
            t += 10
            for stream, z in zip(height, (H, row[8])):
                print(i, i, f'{t:.6f}', 1, *np.degrees([roll, pitch, yaw]), z, 1, f'{t:.6f}', file=stream)
            # Идеальные скорости q,r для текущих углов. Проекция на вертикаль возвращает yaw_rate.
            dp = (pitch-poses[i-1, 2])*FPS if i else 0.
            dy = poses[1, 3]*FPS*math.cos(pitch)
            q = dp*math.cos(roll)+dy*math.sin(roll)
            r = -dp*math.sin(roll)+dy*math.cos(roll)
            print(i, f'{t:.6f}', 1, f'{t:.6f}', q, r, file=gyro)
            # Контроль с настоящей веткой JC02. Датчик появляется через 2 с на высоте 40 м.
            if i >= 2*FPS:
                print(f'{t:.6f}', round(row[8]*1000), 1, i, file=laser)


def replay(folder, poses, uv, ground):
    """@brief Подать одни и те же изображения во все варианты без хранения сырого видео.
    @param folder Папка опыта. @param poses Движение. @param uv Лучи. @param ground Карта.
    @return Ничего. Любой незавершённый прогон считается ошибкой.
    """
    inputs(folder, poses)
    with ExitStack() as stack:
        writers = []
        for key in ('plain_H', 'plain_L', 'ortho_H', 'ortho_L', 'ortho_J'):
            ortho = key.startswith('ortho')
            level = 'L' if key.endswith('L') else 'H'
            laser = 'laser.txt' if key.endswith('J') else 'none.txt'
            cmd = [ROOT/'desktop/build/vo_replay', ROOT/'vo.cfg', folder/(level+'.txt'),
                   folder/laser, '--gyro', folder/'gyro.txt', '-phase-ortho', str(int(ortho)),
                   '-phase-undistort', '1']
            out = stack.enter_context((folder/(key+'.csv')).open('wb'))
            err = stack.enter_context((folder/(key+'.log')).open('wb'))
            writers.append(stack.enter_context(subprocess.Popen(cmd, stdin=subprocess.PIPE,
                                                               stdout=out, stderr=err)))
        for pose in poses:
            frame = image(uv, ground, pose)
            for proc in writers:
                proc.stdin.write(memoryview(frame).cast('B'))
        for proc in writers:
            proc.stdin.close()
        for proc in writers:
            if proc.wait():
                raise RuntimeError(f'Сбой повтора {proc.args}')


def main():
    """@brief Запуск стенда по выбранным текстурам и углам. @return Ничего."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seeds', nargs='+', type=int, default=[17, 43, 89])
    parser.add_argument('--cases', nargs='+', choices=CASES, default=list(CASES))
    args = parser.parse_args()
    cv2.setNumThreads(2)
    uv = rays()
    for seed in args.seeds:
        ground = texture(seed)
        for case in args.cases:
            folder = args.out/str(seed)/case
            folder.mkdir(parents=True, exist_ok=True)
            start = time.monotonic()
            poses = schedule(case)
            replay(folder, poses, uv, ground)
            print(seed, case, len(poses), round(time.monotonic()-start, 2), flush=True)


if __name__ == '__main__':
    main()
