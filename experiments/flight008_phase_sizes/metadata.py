"""Привязка кадров MP4 к экспозиции, записанным позам и высоте, без координат GPS в данных VO."""
import csv
import math
from pathlib import Path

here=Path(__file__).resolve().parent
flight=next((here.parents[1]/'video/flights').glob('*__008_0101_1203'))
def rows(name):
    with (flight/name).open(errors='replace') as f:
        yield from csv.DictReader(line for line in f if not line.startswith('#') and '\0' not in line)

if __name__=='__main__':
    frames={int(r['frame']):r for r in rows('frames.csv')}
    heights={int(r['frame']):r['frame_fc_m'] for r in rows('track.csv')}
    gps=[float(r['t']) for r in rows('gps_track.csv') if int(r['fix'])>=3]
    with (here/'meta.txt').open('w') as f:
        for r in rows('video_index.csv'):
            i,k=int(r['video_index']),int(r['frame'])
            if 2970<i<4500: continue
            t=int(r['capture_ns'])/1e9
            v=frames.get(k,{})
            h=float(heights.get(k) or 'nan')
            usable=k in frames and gps[0]<=t<=gps[-1]
            imu=bool(v.get('roll_deg')) and (v['sync_valid']=='1' or 0<=float(v['mav_age_ms'] or 'inf')<200)
            print(i, '%.9f'%t, int(usable), int(imu), *[v.get(axis) or 0 for axis in ('roll_deg','pitch_deg','yaw_deg')],h, v.get('sync_epoch') or 0,file=f)
    with (here/'laser.txt').open('w') as f:
        for r in rows('range.csv'):
            if r['kind']=='RX' and r['result'] in ('ok','no_value'):
                print('%.9f'%(int(r['mono_ns'])/1e9),r['mm'] if r['result']=='ok' else -1,r['session'],r['seq'],file=f)
