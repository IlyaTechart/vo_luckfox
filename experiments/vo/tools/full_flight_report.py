#!/usr/bin/env python3
"""@file full_flight_report.py
@brief Ошибка полных повторных прогонов относительно GPS из mav.csv; GPS не участвует в работе VO.
Запуск: tools/webui/.venv/bin/python tools/full_flight_report.py.
Один постоянный поворот/зеркальность согласуют неизвестные оси камеры с востоком/севером;
масштаб в основных метриках не подгоняется. Разрывы GPS не интерполируются при оценке.
"""
import csv
import json
import math
import html as html_escape
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]  ##< Корень проекта.
OUT = ROOT/'desktop/logs/full_flight_20261116'  ##< Результаты исследования.
FLIGHT = ROOT/'video/flights/007_0101_1202'  ##< Исходная запись.


def read_rows(path):
    """@brief CSV в список словарей. @param path путь @return строки."""
    with open(path) as f:
        return list(csv.DictReader(f))


def gps_reference():
    """@brief POS с хорошим GPS-fix, в часах платы. @return (t, EN, скорость), общий диапазон."""
    points = []
    fix,fix_t = 0,-1e9
    for r in read_rows(FLIGHT/'mav.csv'):
        t = float(r['t'])
        if r['msg']=='GPS':
            fix,fix_t = int(r['fix'] or 0),t
        if r['msg']=='POS' and fix>=3 and t-fix_t<2 and r['lat'] and r['lon']:
            lat,lon = float(r['lat']),float(r['lon'])
            if lat and lon:
                points.append([t,lat,lon,math.hypot(float(r['vn']),float(r['ve']))])
    data = np.array(points)
    t = data[:,0]
    lat0,lon0 = data[0,1:3]
    xy = np.column_stack(((data[:,2]-lon0)*math.pi/180*6378137*math.cos(lat0*math.pi/180),
                          (data[:,1]-lat0)*math.pi/180*6378137))
    # Та же двухсекундная фильтрация GPS, что в track_compare.py: убрать шум координат на стоянке.
    left,right = np.searchsorted(t,t-1),np.searchsorted(t,t+1)
    c = np.vstack((np.zeros(2),np.cumsum(xy,axis=0)))
    xy = (c[right]-c[left])/np.maximum(right-left,1)[:,None]
    return t,xy,data[:,3]


def trajectory(result, method):
    """@brief Восстановить приращения каждого метода из общего прогона; состояние KLT от фазы не зависит.
    @param result JSON прогона @param method selected/klt/phase_no_still @return t, xy.
    """
    frames = result['frames']
    t = np.array([r['t'] for r in frames])
    f = 960/(2*math.tan(result['options']['hfov']*math.pi/360))
    xy = np.zeros((len(frames),2))
    for i,r in enumerate(frames):
        if i:
            xy[i] = xy[i-1]
        h = r['height']
        if i==0 or h is None or h<=0:
            continue
        if method=='klt':
            dx,dy = (r['klt_dx'],r['klt_dy']) if r['klt_status']!='LOST' else (0,0)
        elif method=='phase_no_still':
            dx,dy = (r['phase_dx'],r['phase_dy']) if r['response']>=result['options']['response'] else (0,0)
        else:
            dx,dy = r['dx'],r['dy']
        xy[i] += np.array([dx,dy])*h/f
    return t,xy


def align(predicted, reference, allow_scale=False):
    """@brief Один постоянный поворот и возможная зеркальность; начало фиксировано.
    @param predicted VO @param reference GPS @param allow_scale диагностическая подгонка @return xy, параметры.
    """
    best = None
    for mirror in [1,-1]:
        p = predicted*np.array([1,mirror])
        a = math.atan2(np.sum(p[:,0]*reference[:,1]-p[:,1]*reference[:,0]),
                       np.sum(p*reference))
        R = np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
        p = p@R.T
        scale = np.sum(p*reference)/max(np.sum(p*p),1e-12) if allow_scale else 1.
        p *= scale
        mse = np.mean(np.sum((p-reference)**2,axis=1))
        if best is None or mse<best[0]:
            best = mse,p,{'rotation_deg':math.degrees(a),'mirror':mirror,'scale':scale}
    return best[1:]


def evaluate(t,xy,gt,gxy,speed):
    """@brief Общая сетка 1 Гц; исключить GPS-разрывы >0,5 с. @return метрики и серии графиков."""
    grid = np.arange(math.ceil(max(t[0],gt[0])),math.floor(min(t[-1],gt[-1]))+1,dtype=float)
    nearest = np.searchsorted(gt,grid)
    valid = (nearest>0)&(nearest<len(gt))
    nearest = np.clip(nearest,1,len(gt)-1)
    valid &= (gt[nearest]-gt[nearest-1])<=.5
    p = np.column_stack([np.interp(grid,t,xy[:,j]) for j in [0,1]])
    g = np.column_stack([np.interp(grid,gt,gxy[:,j]) for j in [0,1]])
    anchor = np.flatnonzero(valid)[0]
    p -= p[anchor]
    g -= g[anchor]
    fitted,parameters = align(p[valid],g[valid])
    _,scaled = align(p[valid],g[valid],True)
    a = parameters['rotation_deg']*math.pi/180
    R = np.array([[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]])
    p = (p*np.array([1,parameters['mirror']]))@R.T
    error = np.linalg.norm(p-g,axis=1)
    pairs = valid[1:]&valid[:-1]
    gps_path = float(np.sum(np.linalg.norm(np.diff(g,axis=0),axis=1)[pairs]))
    # Для длины пути используем то же окно 2 с на исходных временных метках, что и для GPS.
    left,right = np.searchsorted(t,t-1),np.searchsorted(t,t+1)
    cumulative = np.vstack((np.zeros(2),np.cumsum(xy,axis=0)))
    smoothed = (cumulative[right]-cumulative[left])/np.maximum(right-left,1)[:,None]
    path_p = np.column_stack([np.interp(grid,t,smoothed[:,j]) for j in [0,1]])
    vo_path = float(np.sum(np.linalg.norm(np.diff(path_p,axis=0),axis=1)[pairs]))
    native = np.clip(np.searchsorted(gt,t),1,len(gt)-1)
    native_valid = (t>=gt[0])&(t<=gt[-1])&((gt[native]-gt[native-1])<=.5)
    raw_path = float(np.sum(np.linalg.norm(np.diff(xy,axis=0),axis=1)[native_valid[1:]&native_valid[:-1]]))
    last = np.flatnonzero(valid)[-1]
    moving = valid & (np.interp(grid,gt,speed)>.25)
    rpe_mask = valid[30:]&valid[:-30]
    # Относительная ошибка 30 с только там, где внутри окна нет GPS-пропуска.
    for i in range(30,len(valid)):
        rpe_mask[i-30] &= bool(np.all(valid[i-30:i+1]))
    rpe = np.linalg.norm((p[30:]-p[:-30])-(g[30:]-g[:-30]),axis=1)
    metrics = dict(rmse_m=float(np.sqrt(np.mean(error[valid]**2))),
                   end_error_m=float(error[last]),max_error_m=float(np.max(error[valid])),
                   gps_path_m=gps_path,vo_path_m=vo_path,vo_path_raw_m=raw_path,path_ratio=vo_path/max(gps_path,1e-9),
                   end_error_pct_path=float(100*error[last]/max(gps_path,1e-9)),
                   rmse_pct_path=float(100*np.sqrt(np.mean(error[valid]**2))/max(gps_path,1e-9)),
                   gps_samples=int(valid.sum()),gps_excluded=int((~valid).sum()),
                   rpe30_rmse_m=float(np.sqrt(np.mean(rpe[rpe_mask]**2))),
                   moving_rmse_m=float(np.sqrt(np.mean(error[moving]**2))) if moving.any() else None,
                   diagnostic_scale=scaled['scale'],**parameters)
    return metrics,dict(t=grid[valid].tolist(),x=p[valid,0].tolist(),y=p[valid,1].tolist(),
                        gx=g[valid,0].tolist(),gy=g[valid,1].tolist(),error=error[valid].tolist())


def warp_coverage(result):
    """@brief Оценить долю реального изображения после текущей гомографии на сетке 64×36.
    @param result прогон с IMU @return диагностические строки. Это геометрия маски, не новый расчёт VO.
    """
    frames = result['frames']
    times = np.array([r['t'] for r in frames])
    yaw,last = 0,None
    ys = []
    for r in frames:
        y = r['telemetry']['yaw']
        if y is not None:
            y = math.radians(y)
            if last is not None:
                yaw += math.remainder(y-last,2*math.pi)
            last = y
        ys.append(yaw)
    f = 960/(2*math.tan(math.radians(result['options']['hfov']/2)))
    K = np.array([[f,0,480],[0,f,270],[0,0,1.]])
    u,v = np.meshgrid(np.linspace(0,959,64),np.linspace(0,539,36))
    pixels = np.vstack([u.ravel(),v.ravel(),np.ones(u.size)])
    out = []
    for sec in [350,450,490,510,550]:
        i = int(np.argmin(abs(times-sec)))
        a = frames[i]['telemetry']
        roll,pitch = math.radians(a['roll']),math.radians(a['pitch'])
        cr,sr,cp,sp,cy,sy = math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch),math.cos(ys[i]),math.sin(ys[i])
        R = np.array([[cy,-sy,0],[sy,cy,0],[0,0,1.]])@np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])@np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
        q = K@R.T@np.linalg.inv(K)@pixels
        q = q[:2]/q[2:]
        valid = (q[0]>=0)&(q[0]<960)&(q[1]>=0)&(q[1]<540)
        out.append(dict(board_t=frames[i]['t'],video_t=frames[i]['video_time'],
                        image_pct=float(100*valid.mean()),response=frames[i]['response']))
    return out


def main():
    """@brief Сравнить варианты, сохранить метрики, Markdown и автономный HTML с графиками."""
    gt,gxy,speed = gps_reference()
    variants = [('phase_no_imu','klt','KLT без углов IMU'),
                ('phase_no_imu','selected','Фаза 64 без IMU (курс KLT)'),
                ('phase_imu','klt','KLT + углы IMU'),
                ('phase_imu','phase_no_still','Фаза 64 + углы IMU'),
                ('phase_imu','selected','Фаза 64 + углы IMU + покой')]
    results,series,coverage = {},{},{}
    for file,method,label in variants:
        data = json.loads((OUT/(file+'.json')).read_text())
        t,xy = trajectory(data,method)
        if method=='selected':
            saved = np.zeros_like(xy)
            for i,r in enumerate(data['frames']):
                saved[i] = [r['x_m'],r['y_m']] if r['x_m'] is not None else saved[max(0,i-1)]
            if np.max(np.linalg.norm(saved-xy,axis=1))>.01:
                raise ValueError('Восстановленный путь не совпал с результатом платы')
        metrics,s = evaluate(t,xy,gt,gxy,speed)
        first_height = next(i for i,r in enumerate(data['frames']) if r['height'] is not None)
        later,_ = evaluate(t[first_height:],xy[first_height:],gt,gxy,speed)
        metrics['after_height_rmse_m'] = later['rmse_m']
        metrics['after_height_end_error_m'] = later['end_error_m']
        metrics['after_height_start_t'] = float(t[first_height])
        results[label] = metrics
        series[label] = s
        fr = data['frames']
        coverage[file] = {'frames':len(fr),'height_valid':sum(r['height'] is not None for r in fr),
                          'angles_used':sum(bool(r['imu']) for r in fr),
                          'angles_available':sum(all(r['telemetry'][k] is not None for k in ['roll','pitch','yaw']) for r in fr),
                          'accelerometer_valid':sum(r['telemetry']['ax'] is not None for r in fr),
                          'stationary':sum(bool(r['stationary']) for r in fr),
                          'first_positive_height_t':next(r['t'] for r in fr if r['height'] is not None),
                          'options':data['options']}
    with open(FLIGHT/'track.csv') as f:
        original = list(csv.DictReader(line for line in f if not line.startswith('#')))
    ot = np.array([float(r['t']) for r in original])
    oxy = np.array([[float(r['x_m']),float(r['y_m'])] for r in original])
    keep = (ot>=t[0])&(ot<=t[-1])
    m,s = evaluate(ot[keep],oxy[keep],gt,gxy,speed)
    first_height_t = coverage['phase_imu']['first_positive_height_t']
    later = keep & (ot>=first_height_t)
    lm,_ = evaluate(ot[later],oxy[later],gt,gxy,speed)
    m['after_height_rmse_m'] = lm['rmse_m']
    m['after_height_end_error_m'] = lm['end_error_m']
    results['Исходный VO в полёте (1920 px)'] = m
    series['Исходный VO в полёте (1920 px)'] = s
    (OUT/'metrics.json').write_text(json.dumps(results,ensure_ascii=False,indent=2))
    (OUT/'coverage.json').write_text(json.dumps(coverage,ensure_ascii=False,indent=2))
    warp = warp_coverage(json.loads((OUT/'phase_imu.json').read_text()))
    (OUT/'warp_coverage.json').write_text(json.dumps(warp,indent=2))
    lines = ['# Полное видео: сравнение с GPS','',
             'GPS используется только после расчёта. Оси согласованы одним постоянным поворотом/зеркальностью по всей траектории; '
             'это благоприятная оценка после обработки, а не калибровка курса в полёте. Масштаб в основных метриках не подгонялся.',
             '', '| Вариант | RMSE, м | Ошибка в конце, м | Макс., м | Путь VO/GPS | RMSE после пригодной H, м | Масштаб для диагностики |',
             '|---|---:|---:|---:|---:|---:|---:|']
    for label,m in results.items():
        lines.append(f'| {label} | {m["rmse_m"]:.2f} | {m["end_error_m"]:.2f} | {m["max_error_m"]:.2f} | {m["path_ratio"]:.3f} | {m["after_height_rmse_m"]:.2f} | {m["diagnostic_scale"]:.3f} |')
    lines += ['', '| Вариант | Ошибка перемещения за 30 с (RMSE), м | RMSE при GPS-скорости >0,25 м/с, м |',
              '|---|---:|---:|']
    for label,m in results.items():
        lines.append(f'| {label} | {m["rpe30_rmse_m"]:.2f} | {m["moving_rmse_m"]:.2f} |')
    lines += ['', '## Диагностика выравнивания по IMU', '',
              'Геометрическая оценка на сетке 64×36: какая часть рабочего кадра после текущей гомографии '
              'попадает внутрь исходного изображения. Остальное заполняется границей. Это вероятный источник '
              'ложного высокого отклика, а не доказательство точности сдвига.', '',
              '| Время видео, с | Время платы, с | Реальное изображение в рабочей области | Отклик фазы |',
              '|---:|---:|---:|---:|']
    for r in warp:
        lines.append(f'| {r["video_t"]:.3f} | {r["board_t"]:.3f} | {r["image_pct"]:.1f}% | {r["response"]:.3f} |')
    lines += ['',f'GPS-путь по доступным участкам: {next(iter(results.values()))["gps_path_m"]:.2f} м.',
              'GPS сглажен окном 2 с, оценка на сетке 1 Гц. Разрывы GPS более 0,5 с исключены. '
              'Для сравнения длины пути VO и GPS сглажены одинаковым окном 2 с на исходных временных метках, затем взяты на сетке 1 Гц. '
              'В metrics.json также есть vo_path_raw_m — сумма приращений VO без сглаживания на кадрах с доступным GPS.',
              'Вторая часть ускорений доступна из .bin; в первой части ускорения отсутствуют. Их интегрирования в координаты нет.',
              'Без IMU фаза измеряет сдвиг, а курс берётся от работающего рядом KLT. С IMU фаза использует '
              'записанные углы контроллера для выравнивания кадра; это ещё не полноценное объединение VO и инерциальной навигации.',
              'Использовано текущее прямое соответствие roll/pitch/yaw контроллера осям камеры, знаки +1. '
              'Установка камеры относительно контроллера отдельно не калибровалась. Поэтому результат с IMU '
              'оценивает именно эту конфигурацию, а не предел точности метода.',
              'Отдельная оценка после появления пригодной высоты заново совмещает начало и оси на этом участке; '
              'сам VO при этом не перезапускается.',
              'Исходный VO в полёте — отдельное сравнение: разрешение 1920 px, другие настройки поиска точек и '
              'старый переход на высоту 100 м при пропадании контроллера. Это не чистое сравнение только алгоритмов.',
              'Повторная обработка сжатого видео на плате без моделирования потерь кадров камеры. '
              '7 лишних отметок rec=1 остаются источником неопределённости соответствия кадров.']
    (OUT/'report.md').write_text('\n'.join(lines)+'\n')
    script = (ROOT/'tools/vendor/plotly-2.35.2.min.js').read_text()
    payload = json.dumps(series,ensure_ascii=False)
    html = '<!doctype html><meta charset="utf-8"><title>Полное видео: ошибка VO</title><style>body{font:16px system-ui;margin:24px}table{border-collapse:collapse}td,th{padding:8px 12px;border:1px solid #ccd3dd;text-align:left}</style><script>'+script+'</script>'
    html += '<h1>Повторный расчёт всего видео на Luckfox</h1><p>Два полных прогона по 11 714 кадров. Один постоянный поворот/зеркальность осей по всей траектории, без подгонки масштаба. GPS — только для проверки.</p><table><tr><th>Вариант</th><th>RMSE, м</th><th>Ошибка в конце, м</th><th>Максимум, м</th></tr>'
    for label,m in results.items():
        html += f'<tr><td>{html_escape.escape(label)}</td><td>{m["rmse_m"]:.2f}</td><td>{m["end_error_m"]:.2f}</td><td>{m["max_error_m"]:.2f}</td></tr>'
    html += '</table><p>Источник — сжатое видео. Исходный VO в полёте работал в другой конфигурации 1920 px. Ускорения используются только для проверки покоя; оси камеры и контроллера отдельно не калибровались. Ошибка относительно GPS не является измерением абсолютной точности.</p><div id="track"></div><div id="error"></div><script>'
    html += 'const data='+payload+';const traces=[];const errors=[];let first=true;for(const [name,s] of Object.entries(data)){if(first){traces.push({x:s.gx,y:s.gy,name:"GPS",mode:"lines",line:{color:"black"}});first=false;}traces.push({x:s.x,y:s.y,name,mode:"lines"});errors.push({x:s.t.map(t=>t-s.t[0]),y:s.error,name,mode:"lines"});}Plotly.newPlot("track",traces,{height:650,xaxis:{title:"Восток, м"},yaxis:{title:"Север, м",scaleanchor:"x"}});Plotly.newPlot("error",errors,{height:500,xaxis:{title:"Время от начала сравнения, с"},yaxis:{title:"Расхождение с GPS, м"}});</script>'
    (OUT/'report.html').write_text(html)
    print(json.dumps(results,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
