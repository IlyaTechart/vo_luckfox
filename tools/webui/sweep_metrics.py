"""@file sweep_metrics.py
@brief Метрики перебора на единой для всех вариантов временной сетке GPS."""
import math
import numpy as np
from flight_timing import log_rows
from research_distance import gps_samples


def sample(t, xy, grid):
    """@brief Интерполировать координаты на сетку; края и разрывы более 0,5 с недействительны."""
    if len(t) < 2 or np.any(np.diff(t) <= 0):
        return np.full((len(grid), 2), np.nan)
    grid = np.where(abs(grid-t[0])<1e-7,t[0],np.where(abs(grid-t[-1])<1e-7,t[-1],grid))
    out = np.column_stack([np.interp(grid, t, axis, left=np.nan, right=np.nan) for axis in xy.T])
    right = np.clip(np.searchsorted(t, grid), 1, len(t)-1)
    out[(t[right] - t[right-1] > .5) & (grid != t[right]) & (grid != t[right-1])] = np.nan
    return out


def interval_mask(t, valid, grid):
    """@brief Отметить целые секундные интервалы, включая пропуски внутри интервала."""
    ok = np.zeros(len(grid)-1, dtype=bool)
    for i, (a,b) in enumerate(zip(grid,grid[1:])):
        lo = np.searchsorted(t,a,side='right')-1
        hi = np.searchsorted(t,b)
        if lo >= 0 and hi < len(t):
            ok[i] = valid[lo:hi+1].all() and np.all(np.diff(t[lo:hi+1]) <= .5)
    return ok


def project(xy, angle):
    """@brief Из X вправо, Y вниз в восток/север при указанном курсе верха кадра."""
    c,s = math.cos(angle),math.sin(angle)
    return xy @ np.array([[c,-s],[-s,-c]])


def reference(directory, frames, meta, h0, mount):
    """@brief GPS и исходный путь платы на общей сетке, без подбора поворота по GPS."""
    t = np.array([r[0] for r in meta])
    grid = np.append(np.arange(t[0], t[-1] - 1e-7, 1.), t[-1])
    height_ok = np.array([r[4] is not None and r[4]+h0 > 0 for r in meta])
    ok = interval_mask(t,height_ok,grid)
    g = np.asarray(gps_samples(directory/'mav.csv')) if (directory/'mav.csv').exists() else []
    gps = np.full((len(grid),2),np.nan)
    if len(g) >= 2 and np.all(np.diff(g[:,0])>0):
        xy = np.deg2rad(g[:,[2,1]]-g[0,[2,1]])*6378137
        xy[:,0] *= math.cos(math.radians(g[0,1]))
        gps = sample(g[:,0],xy,grid)
        ok &= interval_mask(g[:,0],np.ones(len(g),dtype=bool),grid)
    else:
        ok[:] = False
    ids = np.flatnonzero(ok)
    origin = ids[0] if ids.size else 0
    gps -= gps[origin]
    # Курс первого кадра задаёт оси варианта. При старте до появления IMU
    # используем первый доступный курс, фиксируя это допущение в отчёте.
    yaw = next((r[2] for r in meta if r[2] is not None), None)
    angle = math.radians((yaw or 0)+mount)
    board = np.full_like(gps,np.nan)
    if (directory/'track.csv').is_file() and yaw is not None:
        path = np.array([[float(r[k]) for k in ('t','x_m','y_m')] for r in log_rows(directory/'track.csv')])
        if len(path):
            board = sample(path[:,0],path[:,1:],grid)
            # Исходный трек уже развёрнут на накопленный курс к началу фрагмента.
            board = project(board,angle-math.radians(float(frames[0].get('psi_deg') or 0)))
            idx = next((i for i in range(origin,len(grid)) if np.isfinite(board[i]).all() and np.isfinite(gps[i]).all()),None)
            if idx is not None:
                board = board-board[idx]+gps[idx]
    return grid,gps,board,ok,origin,angle,yaw


def points(xy, ok):
    """@brief Упаковать линии, сохранив разрывы GPS на графике."""
    out = []
    for i in np.flatnonzero(ok):
        if i == 0 or not ok[i-1]:
            if out:
                out.append(None)
            out.append(xy[i].round(2).tolist() if np.isfinite(xy[i]).all() else None)
        out.append(xy[i+1].round(2).tolist() if np.isfinite(xy[i+1]).all() else None)
    return out


def evaluate(rows, ref):
    """@brief Сравнить все шаги, включая удержание позиции при DROP/LOST."""
    grid,gps,board,ok,origin,angle,yaw = ref
    t = np.array([float(r['t']) for r in rows])
    status = np.array([r['status'] for r in rows])
    delta = np.diff(t,prepend=t[0])
    longest = streak = 0.
    for dt,state in zip(delta,status):
        streak = 0. if state=='OK' else streak+dt
        longest = max(streak,longest)
    used = [r for r in rows if r['status']!='DROP']
    def mean(key):
        return round(sum(float(r[key]) for r in used)/len(used),2) if used else None
    result = dict(frames=len(t),ok_pct=round(100*np.mean(status=='OK'),2),
                  lost_pct=round(100*np.mean(status=='LOST'),2),drop_pct=round(100*np.mean(status=='DROP'),2),
                  longest_s=round(longest,3),pc_ms=mean('pc_ms'),board_ms=mean('board_ms'),lat_ms=mean('lat_ms'),
                  coverage_s=round(float(np.diff(grid)[ok].sum()),2),duration_s=round(t[-1]-t[0],2),
                  rmse=None,end_m=None,vo_m=None,gps_m=None,delta_m=None)
    xy = np.array([[float(r['x_m']),float(r['y_m'])] for r in rows])
    vo = project(sample(t,xy,grid),angle)
    vo -= vo[origin]
    if ok.any():
        for key,tr in [('gps_m',gps),('vo_m',vo)]:
            result[key] = round(float(np.linalg.norm(np.diff(tr,axis=0)[ok],axis=1).sum()),2)
        result['delta_m'] = round(result['vo_m']-result['gps_m'],2)
        if yaw is not None:
            nodes = np.r_[ok,False] | np.r_[False,ok]
            errors = np.linalg.norm((vo-gps)[nodes],axis=1)
            result.update(rmse=round(float(np.sqrt(np.mean(errors**2))),2),end_m=round(float(errors[-1]),2))
    return result,dict(gps=points(gps,ok),board=points(board,ok),vo=points(vo,ok) if yaw is not None else [])
