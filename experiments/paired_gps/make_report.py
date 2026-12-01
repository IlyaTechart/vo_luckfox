"""Строит автономный HTML с траекториями из результатов score.py."""
import csv
import html
import json
from pathlib import Path

here = Path(__file__).resolve().parent
metrics = json.loads((here / 'metrics.json').read_text())
def clock(s):
    return f'{int(s)//60}:{s%60:04.1f}'

curves = []
rows = []
options = []
for index, m in enumerate(metrics):
    name = m['name'].split('12__')[-1].replace('__part', ' · часть ')
    if m['legacy']:
        name += ' *'
    span = f"{clock(m['first_video_s'])}–{clock(m['last_video_s'])}"
    options.append(f'<option value="{index}">{html.escape(name)} · {span}</option>')
    fmt = lambda v: f'{v:.1f}'.replace('.', ',')
    values = [m[k] for k in ('current_rmse', 'experimental_rmse', 'gps_m', 'current_m',
                             'experimental_m', 'current_end', 'experimental_end')]
    cells = ''.join(f'<td>{fmt(v)}</td>' for v in values)
    rows.append(f'<tr><th>{html.escape(name)}</th><td>{span}</td>{cells}</tr>')
    with (here/'runs'/m['name']/'tracks.csv').open() as stream:
        records = list(csv.DictReader(stream))
    sampled = records[::max(1, len(records)//1500)]
    if records[-1] is not sampled[-1]:
        sampled.append(records[-1])
    curves.append([[round(float(row[k]), 3) for row in sampled] for k in
                   ('video_s','gps_e','gps_n','current_e','current_n','experimental_e','experimental_n')])
lib = (here.parents[1]/'tools/vendor/plotly-2.35.2.min.js').read_text()
page = '''<!doctype html><html lang="ru"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Сравнение VO с GPS</title><style>
body{font:16px/1.55 system-ui,sans-serif;color:#152635;max-width:1360px;margin:auto;padding:24px}h1{font-size:1.8rem}h2{font-size:1.3rem}
.scroll{overflow:auto}table{border-collapse:collapse;font-variant-numeric:tabular-nums}td,th{border-bottom:1px solid #ccc;padding:7px 12px;text-align:right}
th:first-child,td:nth-child(2){white-space:nowrap}th:first-child{text-align:left}select{font:inherit;padding:5px}.plot{height:530px}
</style><h1>Визуальная одометрия и GPS на пяти записях</h1>
<p>Все значения в таблице — метры. RMSE учитывает расстояние между синхронными позициями на всём участке с весом по длительности.</p>
<div class="scroll"><table><thead><tr><th>Запись</th><th>Время MP4</th><th>RMSE VO</th><th>RMSE экспер.</th><th>Путь GPS</th><th>Путь VO</th><th>Путь экспер.</th><th>Финиш VO</th><th>Финиш экспер.</th></tr></thead><tbody>ROWS</tbody></table></div>
<h2>Траектории и расхождение во времени</h2><label>Участок <select id="choice">OPTIONS</select></label><div id="map" class="plot"></div><div id="error" style="height:340px"></div>
<h2>Условия сравнения</h2><p>Общий старт в начале каждой строки. Направление осей задаётся курсом полётника, масштаб — датчиками. GPS служит эталоном сравнения. В отчёт вошли участки с валидными GPS и телеметрией. Интервалы между GPS-измерениями более 2 с исключены из RMSE и длин пути. Время на оси графика соответствует проигрывателю, расчёт привязан к часам платы.</p>
<p>На 001, 007 и 008 ряд разделён при направлении камеры выше горизонта по данным полётника или при разрыве телеметрии более 2 с. Поэтому вторая часть каждой из этих записей начинается с нулевой ошибки. * У 007 отсутствует индекс кадров, синхронизация восстановлена по порядку записи и является приблизительной. На 008 ранее отбирались параметры эксперимента.</p>
<p>Штатный трекер запускается с переключением фазы и KLT по высоте и штатным расчётом метров. Эксперимент использует фазовую корреляцию с подсказкой предыдущей визуальной скорости, курс полётника и затухающий прогноз на потерях. При свежем дальномере вертикальная составляющая дальности имеет вес 70%, высота полётника — 30%. При отсутствии дальности используется высота полётника. Сырые журналы дальномера доступны у 001 и 008. Оба прогона выполнены на ПК с моделью очереди RV1106 и на общем наборе декодированных кадров. KLT работает на CPU ПК. Это оценка поведения на записях.</p>
<script>LIBRARY</script><script>
const all=DATA, names=['GPS','Текущий VO','Визуальная скорость + ФК'], colors=['#1565ab','#d55e00','#008363'];
function draw(){const d=all[Number(document.querySelector('#choice').value)];
const opts={responsive:true,displaylogo:false};
const traces=names.map((name,i)=>({name,x:d[1+i*2],y:d[2+i*2],customdata:d[0],mode:'lines',line:{color:colors[i]},hovertemplate:'Видео %{customdata:.1f} с<br>Восток %{x:.1f} м<br>Север %{y:.1f} м<extra>'+name+'</extra>'}));
Plotly.react('map',traces,{xaxis:{title:'Восток, м'},yaxis:{title:'Север, м',scaleanchor:'x'},legend:{orientation:'h'},margin:{t:25,r:15}},opts);
const errors=names.slice(1).map((name,j)=>({name,x:d[0],y:d[3+j*2].map((e,k)=>Math.hypot(e-d[1][k],d[4+j*2][k]-d[2][k])),mode:'lines',line:{color:colors[j+1]}}));
Plotly.react('error',errors,{xaxis:{title:'Время видео, с'},yaxis:{title:'Расхождение с GPS, м'},legend:{orientation:'h'},margin:{t:15,r:15}},opts)}
document.querySelector('#choice').onchange=draw;draw();</script></html>'''
(here/'report.html').write_text(page.replace('ROWS',''.join(rows)).replace('OPTIONS',''.join(options)).replace('DATA',json.dumps(curves,separators=(',',':'))).replace('LIBRARY',lib))
