"""Сверка общей подачи двух экспериментов с первичными метками и высотами, без GPS-подгонки."""
import csv
import hashlib
import json
import math
from pathlib import Path

here=Path(__file__).resolve().parent
root=here.parents[1]
d=root/'video/flights/001_0101_1203'
meta=root/'experiments/results/input.csv'

def records(file):
    with file.open() as f:
        return list(csv.DictReader(line for line in f if not line.startswith('#')))

def first_value(row, keys):
    for key in keys:
        value=float(row[key] or 'nan')
        if math.isfinite(value):
            return value
    return math.nan

def sha(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()

frames={int(r['frame']):r for r in records(d/'frames.csv')}
track={int(r['frame']):r for r in records(d/'track.csv')}
mapping=records(d/'video_index.csv')[12600:]
with meta.open() as stream:
    parsed=list(csv.reader(stream))
for i,raw in enumerate(parsed):
    fid=int(raw[0]); f=frames[fid]; m=track[fid]; v=mapping[i]
    assert int(v['frame'])==fid and f['capture_ns']==v['capture_ns'] and int(v['video_index'])==12600+i
    values=[int(v['capture_ns'])*1e-9, float(f['roll_deg']),float(f['pitch_deg']),float(f['yaw_deg']),
            first_value(m,['recent_laser_m','frame_fc_m']),first_value(m,['h_m','recent_laser_m','fc_interval_m'])]
    assert all(math.isclose(x,float(y),abs_tol=1e-9) for x,y in zip(values,raw[1:],strict=True))
assert len(parsed)==6816 and all(int(r['frame']) not in track or int(r['frame']) not in frames for r in mapping[len(parsed):])
manifest={p.name:sha(p) for p in [meta,*[d/n for n in ('video.mp4','vo.cfg','frames.csv','track.csv','video_index.csv','gps_track.csv')]]}
(here/'results/inputs.sha256.json').write_text(json.dumps(manifest,indent=2)+'\n')
print('6816 синхронных кадров; проверены углы, высоты и шкала видео.')
