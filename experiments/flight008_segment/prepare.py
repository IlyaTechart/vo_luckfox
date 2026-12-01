"""Выбирает экспозиции от 0:35 до 1:39 включительно и их синхронизированную ориентацию."""
import csv
import math
from pathlib import Path

flight = next(Path('../flights').glob('*__008_0101_1203'))
def rows(name):
    with (flight/name).open() as stream:
        yield from csv.DictReader(row for row in stream if not row.startswith('#'))
indices = [r for r in rows('video_index.csv') if 1050 <= int(r['video_index']) <= 2970]
frames = {r['frame']:r for r in rows('frames.csv') if int(indices[0]['frame']) <= int(r['frame']) <= int(indices[-1]['frame'])}
assert [int(i['video_index']) for i in indices] == list(range(1050,2971))
cfg = dict(line.split('#')[0].split() for line in (flight/'vo.cfg').read_text().splitlines() if line.strip().startswith('-'))
Path('.build/focal').write_text(str(960/math.tan(math.radians(float(cfg['-cam-hfov']))/2)))
with Path('.build/attitudes.csv').open('w') as out, Path('.build/heights.csv').open('w') as h:
    poses, heights = csv.writer(out),csv.writer(h)
    for i in indices:
        a=frames[i['frame']]
        assert a['capture_ns']==i['capture_ns']
        t=int(a['capture_ns'])*1e-9
        pose=[float(a[k]) for k in ('roll_deg','pitch_deg','yaw_deg','ms_prep')]
        assert all(map(math.isfinite,pose))
        poses.writerow([i['video_index'],t,*pose])
        heights.writerow([t,float(a['alt_rel_m'])+float(cfg['-track-h0'])])
