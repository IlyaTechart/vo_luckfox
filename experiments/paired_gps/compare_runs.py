"""Выделяет непрерывные интервалы, на которых луч камеры направлен к земле."""
import csv, itertools, json, math, shutil
from concurrent.futures import ThreadPoolExecutor
from run import HERE,ROOT,prepare,run

def tables(p,sep=','):
    with p.open() as f:return list(csv.reader(f,delimiter=sep))
def emit(p,data,sep=','):
    with p.open('w') as f:csv.writer(f,delimiter=sep,lineterminator='\n').writerows(data)
def split(out,video,focal):
    poses=tables(out/'poses.csv')
    baseline=tables(out/'baseline_meta.txt',' ')
    heights=tables(out/'heights.csv')
    laser=tables(out/'laser.txt',' ')
    groups=[];previous=None
    for i,r in enumerate(poses):
        t=float(r[1])
        if math.cos(math.radians(float(r[2])))*math.cos(math.radians(float(r[3])))<=0:
            previous=None
            continue
        if previous is None or t-previous>2: groups.append([])
        groups[-1].append(i)
        previous=t
    specs=[]
    for idx,group in enumerate(groups,1):
        target=HERE/'runs'/(out.name+(f'__part{idx}' if len(groups)>1 else ''))
        target.mkdir(parents=True,exist_ok=True)
        rows=[poses[i] for i in group]
        base=[list(baseline[i]) for i in group]
        yaw=float(base[0][4])
        for row in base:
            yaw+=math.remainder(float(row[4])-yaw,360.)
            row[4]=yaw
        t0,t1=float(rows[0][1]),float(rows[-1][1])
        emit(target/'poses.csv',rows)
        emit(target/'baseline_meta.txt',base,' ')
        emit(target/'heights.csv',[heights[i] for i in group])
        emit(target/'laser.txt',[r for r in laser if t0<=float(r[0])<=t1],' ')
        info=json.loads((out/'input.json').read_text())
        ids=[int(r[0]) for r in rows]
        info.update(first=ids[0],last=ids[-1],n=len(ids),first_yaw=float(rows[0][4]),laser_ok=sum(t0<=float(r[0])<=t1 and int(r[1])>0 for r in laser))
        (target/'input.json').write_text(json.dumps(info))
        shutil.copyfile(out/'gps.csv',target/'gps.csv')
        filters=[]
        for _,g in itertools.groupby(enumerate(ids),lambda pair:pair[1]-pair[0]):
            block=list(g);filters.append(f'between(n,{block[0][1]},{block[-1][1]})')
        (target/'selection.txt').write_text("select='"+'+'.join(filters)+"',extractplanes=y")
        specs.extend((target,video,focal,m) for m in ('current','measure'))
    return specs
if __name__=='__main__':
    jobs=[]
    for f in sorted((ROOT/'video/flights').iterdir()):
        if (f/'frames.csv').is_file():
            a=prepare(f)
            if a:jobs.extend(split(*a))
    with ThreadPoolExecutor(max_workers=5) as workers:
        list(workers.map(run,jobs))
