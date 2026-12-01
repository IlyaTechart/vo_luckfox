"""Сохраняет сравнение на объединённом участке и на каждом фрагменте."""
import csv
import json
import math

COLUMNS = ['source_video_s','capture_s','gps_e_m','gps_n_m','vo_e_m','vo_n_m','gps_path_m','vo_path_m','separation_m']
PROFILES = {
    'base': ('Исходный вариант 50/50', .5, 0, False, 1),
    'keep_weights': ('50/50 с затуханием за 0,5 с', .5, .5, True, 1),
    'weights_only': ('70% лазер, 30% ФК без прогноза', .3, 0, False, 1),
    'short': ('70% лазер, прогноз до 2 с', .3, 2., True, 5),
    'selected': ('70% лазер, прогноз до 4 с', .3, 4., True, 5),
}

def block_summary(rows):
    sq=dt=0
    for a,b in zip(rows,rows[1:]):
        u=complex(a[2]-a[4],a[3]-a[5])
        v=complex(b[2]-b[4],b[3]-b[5])
        span=b[1]-a[1]
        sq+=span*(abs(u)**2+(u.conjugate()*v).real+abs(v)**2)/3
        dt+=span
    return dict(gps_m=rows[-1][6]-rows[0][6],vo_m=rows[-1][7]-rows[0][7],rmse_m=math.sqrt(sq/dt),end_m=rows[-1][-1])

def save(inputs, refs, compare, here):
    results={}
    curves={}
    for key,(label,*args) in PROFILES.items():
        metrics,points=compare(inputs,refs,*args)
        results[key]={'name':label,**metrics}
        curves[key]=points
    points=curves['selected']
    half=len(refs[0][0])
    assert points[half-1][2:]==points[half][2:]
    blocks=[block_summary(points[:half]),block_summary(points[half:])]
    # Доля пути, полученная прогнозом при LOST, по покадровым координатам.
    predicted=0.
    for (times,samples),part in zip(inputs,(points[:half],points[half:])):
        at={r[1]:r[7] for r in part}
        predicted+=sum(at[t]-at[prev] for (t,_,mode,*_),prev in zip(samples,times) if mode=='LOST')
    (here/'metrics.json').write_text(json.dumps(dict(variants=results,selected_segments=blocks,predicted_m=predicted),ensure_ascii=False,indent=2)+'\n')
    with (here/'tracks.csv').open('w') as stream:
        writer=csv.writer(stream)
        writer.writerow(COLUMNS)
        writer.writerows([round(n,6) for n in row] for row in points)
    html="""<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Полёт 008 · сравнение</title><style>body{max-width:1100px;margin:2rem auto;padding:0 1rem;font:16px system-ui;color:#253549}#map{height:62vh}#error,#length{height:36vh}</style><h1>Полёт 008 · GPS и визуальная одометрия</h1><p>0:35–1:39 и 2:30–5:21. Оба трека стартуют в (0, 0). После вырезки каждый продолжается с собственной последней позиции.</p>"""
    m=results['selected']
    html+=f"<p>GPS {m['gps_m']:.1f} м · VO {m['vo_m']:.1f} м · RMSE {m['rmse_m']:.1f} м · на финише {m['end_m']:.1f} м. Параметры выбраны по этому полёту.</p>"
    html+='<div id="map"></div><div id="error"></div><div id="length"></div><script>'+(here.parent/'vo/tools/vendor/plotly-2.35.2.min.js').read_text()+'</script><script>'
    # На оси исходного видео между отрезками оставляем разрыв.
    def values(seq,col):
        return [r[col] for r in seq[:half]]+[None]+[r[col] for r in seq[half:]]
    for panel,ylabel in [('map','Север, м'),('error','Расхождение, м'),('length','Длина пути, м')]:
        traces=[]
        for label,key,color in [('GPS','gps','#1479ad'),('VO с прогнозом','selected','#db640d'),('Исходный VO','base','#676e7b')]:
            if panel=='error' and key=='gps':
                continue
            p=curves.get(key,points)
            col= (3 if key=='gps' else 5) if panel=='map' else (6 if key=='gps' else 7) if panel=='length' else 8
            xcol=(2 if key=='gps' else 4) if panel=='map' else 0
            traces.append(dict(name=label,x=values(p,xcol),y=values(p,col),mode='lines',visible='legendonly' if key=='base' else True,line=dict(color=color),customdata=values(p,0),hovertemplate='Исходное видео %{customdata:.2f} с<br>%{x:.2f}, %{y:.2f}'))
        layout=dict(margin=dict(t=30),xaxis=dict(title='Восток, м' if panel=='map' else 'Исходное видео, с'),yaxis=dict(title=ylabel))
        if panel=='map':layout['yaxis']['scaleanchor']='x'
        html+=f'Plotly.newPlot("{panel}",{json.dumps(traces)},{json.dumps(layout)},{{responsive:true,scrollZoom:true}});'
    (here/'comparison.html').write_text(html+'</script></html>')
    print(json.dumps(dict(results=results,blocks=blocks,predicted_m=predicted),indent=2,ensure_ascii=False))
