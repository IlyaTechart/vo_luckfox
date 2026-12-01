"""Сводка аппаратного A/B. Эталон синтетики задан; для видео доступна лишь перекрёстная проверка."""
import argparse
import csv
import gzip
import subprocess
from pathlib import Path
import cv2 as cv
import numpy as np
from run import WIDTH, HEIGHT, SHIFTS, decoder

def load(path):
    """Разбирает только строки стенда, пропуская служебный вывод Rockit."""
    pairs, points = {}, {}
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'rt', errors='replace') as log:
        for row in csv.reader(log):
            if row and row[0] == 'pair':
                index = int(row[1])
                pairs[index] = list(map(float, row[2:]))
                points[index] = []
            elif row and row[0] == 'pt':
                points[int(row[1])].append(list(map(float,row[2:])))
    for index in points:
        points[index] = np.array(points[index], dtype=np.float32).reshape(-1,8)
        assert len(points[index]) == pairs[index][0]
    return pairs, points

def cpu_reference(prev, cur, pts):
    """Независимое сравнение с OpenCV LK, отбрасываем плохой обратный ход."""
    args = dict(winSize=(21,21), maxLevel=3,
                criteria=(cv.TERM_CRITERIA_EPS|cv.TERM_CRITERIA_COUNT,30,.01))
    p = np.ascontiguousarray(pts.reshape(-1,1,2))
    q, ok, _ = cv.calcOpticalFlowPyrLK(prev,cur,p,None,**args)
    back, ok2, _ = cv.calcOpticalFlowPyrLK(cur,prev,q,None,**args)
    q = q[:,0]
    valid = (ok[:,0]!=0) & (ok2[:,0]!=0) & (np.linalg.norm(back[:,0]-pts,axis=1)<1)
    valid &= (q[:,0]>=0)&(q[:,0]<WIDTH)&(q[:,1]>=0)&(q[:,1]<HEIGHT)
    return q, valid

def measure(rows, ref, valid):
    """Считает правильные точки от всех пригодных для проверки, включая потери."""
    results = []
    statuses, coords = [], []
    for offset in (2,5):
        status = rows[:,offset]
        if not np.isin(status,[0,1]).all():
            raise RuntimeError('unexpected hardware status')
        q = rows[:,offset+1:offset+3]
        statuses.append(status)
        coords.append(q)
        accepted = status==1
        good = accepted & valid & (np.linalg.norm(q-ref,axis=1)<1)
        results.extend([int(accepted.sum()), int(good.sum())])
    both = (statuses[0]==1)&(statuses[1]==1)
    different = np.count_nonzero(statuses[0]!=statuses[1])
    different_xy = np.count_nonzero(both & (np.linalg.norm(coords[0]-coords[1],axis=1)>.02))
    return [int(valid.sum()),*results,int(different),int(different_xy)]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log',type=Path)
    parser.add_argument('csv',type=Path)
    parser.add_argument('--video',type=Path)
    args=parser.parse_args()
    pairs, points = load(args.log)
    cv.setNumThreads(2)
    with args.csv.open('w') as out:
        writer=csv.writer(out)
        writer.writerow(['frame','seeds','detector_ms','pyramid_ms','current_lk_ms','external_lk_ms',
                         'reference_points','current_status_ok','current_within_1px','sdk_status_ok',
                         'sdk_within_1px','different_status','different_xy_gt_0.02px'])
        if args.video:
            with subprocess.Popen(decoder(args.video),stdout=subprocess.PIPE) as dec:
                prev=None
                frame=0
                while True:
                    buf=dec.stdout.read(WIDTH*HEIGHT)
                    if not buf: break
                    cur=np.frombuffer(buf,np.uint8).reshape(HEIGHT,WIDTH)
                    if prev is not None:
                        p=points[frame]
                        ref, valid = cpu_reference(prev,cur,p[:,:2]) if len(p) else (p[:,:2],np.zeros(0,bool))
                        writer.writerow([frame,*pairs[frame],*measure(p,ref,valid)])
                    prev=cur
                    frame+=1
                if dec.wait() or len(pairs)!=frame-1: raise ValueError('incomplete replay')
        else:
            if len(pairs)!=2*len(SHIFTS): raise ValueError('incomplete synthetic test')
            for i,p in points.items():
                shift=SHIFTS[(i//2)%len(SHIFTS)]
                ref=p[:,:2]+shift
                # При малом отступе исходный угол может выйти за границы кадра.
                valid=(ref[:,0]>=0)&(ref[:,0]<WIDTH)&(ref[:,1]>=0)&(ref[:,1]<HEIGHT)
                writer.writerow([i,*pairs[i],*measure(p,ref,valid)])

if __name__ == '__main__':
    main()
