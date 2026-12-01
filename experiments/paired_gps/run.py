"""Повтор двух вариантов на одинаковых исходных кадрах, без обучения на GPS."""
import csv
import itertools
import json
import math
import pathlib
import re
import subprocess

HERE=pathlib.Path(__file__).resolve().parent
ROOT=HERE.parents[1]
def rows(path):
    with path.open(errors='replace') as stream:
        yield from csv.DictReader(l for l in stream if not l.startswith('#') and '\x00' not in l)
def finite(value):
    try: return math.isfinite(float(value))
    except (TypeError,ValueError): return False
def prepare(f):
    gpfile=f/'gps_track.csv'
    gps=list(rows(gpfile)) if gpfile.exists() else [r for r in rows(f/'mav.csv') if r['msg']=='GPS']
    gps=[r for r in gps if int(r['fix'] or 0)>=3 and finite(r['lat']) and finite(r['lon']) and (float(r['lat']) or float(r['lon']))]
    if not gps:return
    out=HERE/f.name
    out.mkdir(exist_ok=True)
    def write(name,data,sep=','):
        with (out/name).open('w') as stream:
            csv.writer(stream,delimiter=sep,lineterminator='\n').writerows(data)
    write('gps.csv',[(r['t'],r['lat'],r['lon']) for r in gps])
    frames={int(r['frame']):r for r in rows(f/'frames.csv') if (r['frame'] or '').isdigit()}
    count=int(subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames','-of','csv=p=0',str(f/'video.mp4')]))
    indexfile=f/'video_index.csv'
    if indexfile.exists():
        index=[(int(r['video_index']),int(r['frame']),int(r['capture_ns'])*1e-9) for r in rows(indexfile) if r['video_index'].isdigit()]
    else:
        index=[(i,int(r['frame']),float(r['t'])) for i,r in enumerate(r for r in frames.values() if r['rec']=='1')]
    track=list(rows(f/'track.csv'))
    track={int(r['frame']):r for r in track if (r.get('frame') or '').isdigit()}
    t0,t1=float(gps[0]['t']),float(gps[-1]['t'])
    vmeta=[]; bmeta=[]; raw_h=[]; first_yaw=None
    for i,k,t in index:
        if i>=count or k not in frames or not t0<=t<=t1: continue
        r=frames[k]
        fields=['roll_deg','pitch_deg','yaw_deg','ms_prep','alt_rel_m']
        if not all(finite(r.get(key)) for key in fields):continue
        roll,pitch,yaw,prep,h=(float(r[key]) for key in fields)
        if first_yaw is None:first_yaw=yaw
        h+=.3
        vmeta.append((i,t,roll,pitch,yaw,prep))
        confirmed=track.get(k,{}).get('frame_fc_m')
        bmeta.append((*vmeta[-1],max(.1,h),int(r.get('sync_epoch') or 0),int(confirmed is None or finite(confirmed))))
        raw_h.append((i,h))
    assert len(vmeta)>30
    write('poses.csv',vmeta);write('baseline_meta.txt',bmeta,' ');write('heights.csv',raw_h)
    laser=[]
    if (f/'range.csv').exists():
        for r in rows(f/'range.csv'):
            if r['kind']=='RX' and r['result'] in ('ok','no_value'):
                stamp=int(r['mono_ns'])*1e-9
                if vmeta[0][1]<=stamp<=vmeta[-1][1]:
                    laser.append((stamp,int(r['mm']) if r['result']=='ok' else -1,r['session'],r['seq']))
    write('laser.txt',laser,' ')
    with (f/'track.csv').open() as s: hfov=float(re.search(r'hfov_deg=([0-9.]+)',s.readline())[1])
    focal=960/math.tan(math.radians(hfov)/2)
    runs=[]
    for _,g in itertools.groupby(enumerate(vmeta),lambda pair:pair[1][0]-pair[0]):
        block=list(g); runs.append((block[0][1][0],block[-1][1][0]))
    (out/'selection.txt').write_text("select='"+'+'.join(f'between(n,{a},{b})' for a,b in runs)+"',extractplanes=y")
    info=dict(legacy=not indexfile.exists(),focal=focal,hfov=hfov,first_yaw=first_yaw,first=vmeta[0][0],last=vmeta[-1][0],n=len(vmeta),laser_ok=sum(r[1]>0 for r in laser))
    (out/'input.json').write_text(json.dumps(info))
    print(f.name,info,flush=True)
    return out,f/'video.mp4',focal
def run(job):
    out,video,focal,method=job
    decode=['ffmpeg','-nostdin','-v','error','-threads','2','-i',str(video),'-filter_script:v',str(out/'selection.txt'),'-fps_mode','passthrough','-threads','1','-f','rawvideo','-pix_fmt','gray','pipe:1']
    with subprocess.Popen(decode,stdout=subprocess.PIPE) as source:
        if method=='current':
            args=[HERE/'.build/current',ROOT/'vo.cfg',out/'baseline_meta.txt',out/'laser.txt',str(focal)]
            with (out/'baseline.csv').open('w') as dst:
                proc=subprocess.run(args,stdin=source.stdout,stdout=dst)
        else:
            args=[HERE/'.build/measure',out/'poses.csv',out/'steps.csv',str(focal),'1']
            proc=subprocess.run(args,stdin=source.stdout)
        source.stdout.close()
        if source.wait() or proc.returncode: raise RuntimeError((out.name,method,source.returncode,proc.returncode))
    print('done',out.name,method,flush=True)
