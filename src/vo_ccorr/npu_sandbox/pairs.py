"""@file pairs.py
@brief Подготовить две контрольные и две записанные пары. Запуск: python pairs.py video.mp4 > pairs.bin.
"""

import subprocess
import sys
import numpy as np

video = sys.argv[1]
filters = "select='eq(n,340)+eq(n,341)+eq(n,500)+eq(n,501)',extractplanes=y,scale=320:180:flags=area"
raw = subprocess.check_output(
    [
        "ffmpeg",
        "-v",
        "error",
        "-i",
        video,
        "-vf",
        filters,
        "-fps_mode",
        "passthrough",
        "-pix_fmt",
        "gray",
        "-f",
        "rawvideo",
        "-",
    ]
)
frames = np.frombuffer(raw, np.uint8).reshape(4, 180, 320)
noise = np.random.default_rng(334).integers(0, 256, (180, 320), dtype=np.uint8)
# Один и тот же входной кадр должен дать два разных пика при смене шаблона.
for frame, pattern in [
    (noise, noise[23:113, 17:177]),
    (noise, noise[66:156, 121:281]),
    (frames[1], frames[0, 45:135, 80:240]),
    (frames[3], frames[2, 45:135, 80:240]),
]:
    sys.stdout.buffer.write(frame.tobytes())
    sys.stdout.buffer.write(pattern.tobytes())
