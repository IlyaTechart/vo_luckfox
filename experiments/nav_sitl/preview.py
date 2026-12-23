#!/usr/bin/env python3
"""@file preview.py
@brief Сделать облегчённые видео для HTML. После подготовки записей запустить python preview.py.
"""
import csv
import json
from pathlib import Path
import subprocess


def convert(folder):
    """@brief Перекодировать MP4 и проверить каждую метку времени.
    @param folder Подготовленный каталог одного полёта.
    """
    meta = json.loads((folder/'inputs.json').read_text())
    tmp = folder/'preview.tmp.mp4'
    subprocess.run(['ffmpeg', '-nostdin', '-y', '-v', 'error', '-threads', '2',
                    '-i', Path(meta['flight'])/'video.mp4', '-vf', 'scale=640:-2',
                    '-an', '-c:v', 'libx264', '-threads', '2', '-preset', 'ultrafast',
                    '-crf', '27', '-g', '25', '-pix_fmt', 'yuv420p', '-enc_time_base', '1:1000000',
                    '-fps_mode', 'passthrough', '-movflags', '+faststart', tmp], check=True)
    pts = subprocess.check_output(['ffprobe', '-v', 'error', '-select_streams', 'v:0',
                                   '-show_entries', 'packet=pts_time', '-of', 'csv=p=0', tmp], text=True)
    with (folder/'camera.csv').open() as f:
        exposures = [float(row['t']) for row in csv.DictReader(f)]
    error = max(abs(t-float(p)) for t,p in zip(exposures, pts.splitlines(), strict=True))
    if error > .002:
        raise ValueError(f'Рассинхронизация видео {error} с')
    tmp.replace(folder/'preview.mp4')
    print(folder.name, len(exposures), 'кадров. Максимальное отклонение, с', error, flush=True)


if __name__ == '__main__':
    for manifest in sorted((Path(__file__).resolve().parent/'cache').glob('*/inputs.json')):
        convert(manifest.parent)
