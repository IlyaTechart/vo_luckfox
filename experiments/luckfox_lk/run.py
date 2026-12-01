"""Прогон на плате. Запускается на ПК, бинарник стенда уже лежит в /tmp."""
import argparse
from pathlib import Path
import subprocess
import cv2 as cv
import numpy as np

WIDTH, HEIGHT = 1920, 1072
SHIFTS = [(0, 0), (2.5, -1.75), (8, 4), (16, -8), (32, 12), (63, -42)]

def known_frames():
    """Две текстуры с воспроизводимым сдвигом, включая дробную часть пикселя."""
    for seed in (31, 32):
        rng = np.random.default_rng(seed)
        texture = cv.GaussianBlur(rng.integers(256, size=(HEIGHT, WIDTH), dtype=np.uint8), (0, 0), 1.7)
        texture = cv.normalize(texture, None, 0, 255, cv.NORM_MINMAX)
        for dx, dy in SHIFTS:
            yield texture
            yield cv.warpAffine(texture, np.float32([[1, 0, dx], [0, 1, dy]]), (WIDTH, HEIGHT),
                                borderMode=cv.BORDER_REFLECT_101)

def decoder(video):
    """Декодирует оригинальный Y непосредственно на ПК, отсекает 8 последних строк."""
    return ['ffmpeg','-nostdin','-v','error','-i',str(video),'-vf','extractplanes=y,crop=1920:1072:0:0',
            '-f','rawvideo','-pix_fmt','gray','pipe:1']

def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['pairs','video','follow'])
    parser.add_argument('output', type=Path)
    parser.add_argument('--video', type=Path)
    parser.add_argument('--frames', type=int, default=418)
    parser.add_argument('--board', default='luckfox-usb')
    parser.add_argument('--eig', type=int, default=40)
    args = parser.parse_args()
    count = 4*len(SHIFTS) if args.mode == 'pairs' else args.frames
    cmd = ['ssh','-T',args.board,'/tmp/luckfox_lk_compare',str(count),str(args.eig),args.mode]
    with args.output.open('wb') as out:
        if args.mode == 'pairs':
            with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=out) as bench:
                for frame in known_frames():
                    bench.stdin.write(frame.tobytes())
                bench.stdin.close()
                if bench.wait(): raise RuntimeError('board failed')
        else:
            if not args.video: parser.error('--video required')
            with subprocess.Popen(decoder(args.video),stdout=subprocess.PIPE) as dec:
                with subprocess.Popen(cmd,stdin=dec.stdout,stdout=out) as bench:
                    dec.stdout.close()
                    if bench.wait(): raise RuntimeError('board failed')
                rc = dec.wait()
                # Режим образца завершает процесс, когда последняя точка потеряна.
                if rc and not (args.mode == 'follow' and b'exhausted,' in args.output.read_bytes()):
                    raise RuntimeError('decoder failed')

if __name__ == '__main__':
    run()
