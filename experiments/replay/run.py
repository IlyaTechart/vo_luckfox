"""Воспроизведение участка 001_0101_1203 на одной из двух сборок."""
import csv
import math
from pathlib import Path
import subprocess
import sys

here = Path(__file__).resolve().parent
flight = here.parents[1] / 'video/flights/001_0101_1203'
out = here.parent / 'results'
binary = Path(sys.argv[1]).resolve()
if binary.name not in ('baseline', 'polar'):
    raise ValueError(binary)

def rows(name):
    with (flight / name).open() as stream:
        yield from csv.DictReader(row for row in stream if not row.startswith('#'))

def val(row, key):
    return float(row[key] or 'nan')

frames = {int(r['frame']): r for r in rows('frames.csv')}
tracks = {int(r['frame']): r for r in rows('track.csv')}
index = list(rows('video_index.csv'))[420*30:]
meta = out / 'input.csv'
count = 0
last_logged = min(max(frames), max(tracks))
with meta.open('w') as stream:
    writer = csv.writer(stream)
    for record in index:
        fid = int(record['frame'])
        if fid > last_logged:
            break
        f, m = frames[fid], tracks[fid]
        assert int(record['capture_ns']) == int(f['capture_ns'])
        height = val(m,'recent_laser_m')
        if not math.isfinite(height):
            height = val(m,'frame_fc_m')
        # Общий измеренный масштаб интервала; на пропуске бортовой записи
        # используем доступный замер лазера, затем барометр интервала.
        scale = val(m,'h_m')
        if not math.isfinite(scale):
            scale = val(m,'recent_laser_m')
        if not math.isfinite(scale):
            scale = val(m,'fc_interval_m')
        writer.writerow([fid,int(f['capture_ns'])*1e-9,val(f,'roll_deg'),val(f,'pitch_deg'),
                         val(f,'yaw_deg'),height,scale])
        count += 1
assert count and count + 420*30 == int(index[count-1]['video_index']) + 1
with (out/(binary.name+'.csv')).open('w') as result:
    decoder = subprocess.Popen(['ffmpeg','-nostdin','-v','error','-ss','420','-i',str(flight/'video.mp4'),
        '-map','0:v:0','-frames:v',str(count),'-pix_fmt','gray','-f','rawvideo','-threads','1','pipe:1'],
        stdout=subprocess.PIPE)
    try:
        subprocess.run([binary,meta,flight/'vo.cfg'],stdin=decoder.stdout,stdout=result,check=True)
    finally:
        decoder.stdout.close()
        code=decoder.wait()
    assert code == 0
with (out/(binary.name+'.csv')).open() as result:
    assert sum(1 for _ in result) == count + 1
print(binary.name,count)
