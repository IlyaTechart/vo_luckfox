#!/usr/bin/env python3
"""@file review.py
@brief Сводка готовых серий и локальный просмотр. Запуск python review.py full slow --serve.
"""
import argparse
import html
import json
from pathlib import Path
import re
import analysis

BASE = Path(__file__).resolve().parent  ##< Каталог стенда.
NAMES = {'022':'03.12 №022','023':'03.12 №023','04':'04.12','10':'10.12','16':'16.12'}  ##< Даты.


def fmt(x):
    """@brief Формат числа или пропуска. @param x Значение. @return Ячейка."""
    return '—' if x is None else f'{x:,.2f}'.replace(',',' ').replace('.',',')


def build(tags, refresh=False):
    """@brief Собрать проверенные ссылки без публикации полных журналов и конфигураций.
    @param tags Запуски. @param refresh Пересчитать метрики по BIN.
    @return Словарь разрешённых локальных файлов для сервера.
    """
    files, links, rows = {}, [], []
    verified = packets = simulated = queued = 0
    for tag in tags:
        folder = BASE/'runs'/tag
        if not re.fullmatch('[a-zA-Z0-9_-]+',tag) or not folder.is_dir():
            raise ValueError(tag)
        count = 0
        for path in sorted(folder.glob('*/*/metrics.json')):
            out = path.parent
            if (out/'incomplete.json').exists():
                continue
            m = analysis.report(out) if refresh else json.loads(path.read_text())
            prefix = str(out.relative_to(BASE))+'/'
            for name in ('report.html','metrics.json','events.csv','tracks.csv','delivery.csv'):
                if (out/name).is_file():
                    files[prefix+name] = out/name
            preview = BASE/'cache'/m['key']/'preview.mp4'
            if preview.is_file():
                files[str(preview.relative_to(BASE))] = preview
            count += 1
            simulated += int(m['mode']=='sitl')
            if m.get('delivery'):
                queued += m['delivery']['queued']
                verified += m['delivery']['matched']
                packets += m['delivery']['wire']
            if m['scenario'] not in ('return','repeat'):
                continue
            section = next((p['ekf'] for p in m['phases'] if p['confirmed']),{})
            cycle = next(iter(m.get('gps_cycles',[])),{})
            gps = 'Да' if cycle.get('gps_return_t') is not None else '—'
            label = 'Повтор' if m['scenario']=='repeat' else 'Основной'
            values = (section.get('path_m'),section.get('rmse_m'),section.get('exit_m'),
                      section.get('exit_pct'),section.get('max_pause_s'),m['ekf']['exit_m'])
            cells = ''.join('<td>'+fmt(v)+'</td>' for v in values)
            rows.append((m['key'],tag,label,
                         f'<tr><td><a href="{html.escape(prefix)}report.html">{NAMES[m["key"]]} ↗</a></td>'
                         f'<td>{tag} · {label}</td>{cells}<td>{gps}</td></tr>'))
        page = analysis.summary(folder)
        dest = str(page.relative_to(BASE))
        files[dest] = page
        links.append(f'<a href="{dest}">{tag} · {count} отч.</a>')
    style = (BASE/'report.html').read_text().split('<style>')[1].split('</style>')[0]
    page = f"""<!doctype html><html lang="ru"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Смена источника навигации · VO и EKF3</title><style>{style}
nav{{display:flex;flex-wrap:wrap;gap:10px;margin:16px 0}}
nav a{{background:white;padding:9px 16px;border-radius:10px;border:1px solid var(--line)}}
td:nth-child(5){{font-weight:700;color:#a2470f}}td:last-child{{color:var(--green)}}
</style><main><small>ИСПЫТАНИЯ НА ПК &nbsp; / &nbsp; ARDUCOPTER 4.5.4</small>
<h1>GPS → VO → GPS</h1>
<p>Откройте дату для просмотра видео и трёх траекторий на общей шкале.
В каждой серии по ссылкам ниже доступны все её сценарии.</p><nav>{''.join(links)}</nav>
<section class="scroll"><h2>Ошибка EKF3 перед возвратом GPS</h2>
<p>Команды переключения даны на 20% и 75% опорного пути.
Границы для расчёта взяты из журнала EKF3. Путь, RMSE и самая долгая пауза относятся к участку VO.
Финиш измерен уже после команды возврата. Последний столбец показывает возврат флага using_gps.</p>
<table><thead><tr><th>Полёт</th><th>Серия</th><th>Путь, м</th><th>RMSE, м</th>
<th>До GPS, м</th><th>От пути, %</th><th>Пауза, с</th><th>Финиш, м</th><th>GPS</th></tr></thead>
<tbody>{''.join(r[-1] for r in sorted(rows))}</tbody></table>
<p>Прочерк означает отсутствие измерения. Повтор использует тот же сценарий без подмены GPS.
Различия между повторами показывают чувствительность к условиям исполнения стенда.</p></section>
<section><h2>Что проверено</h2>
<p>Запусков SITL · {simulated}. С учётом прогрева в очередь передачи попало {queued} приращений.
На виртуальном UART записано {packets} сообщений VISION_POSITION_DELTA.
По содержимому удалось сопоставить {verified} сообщений с записями VISO.
Применение данных проверяется отдельно по журналам EKF3.</p>
<p>Записанное движение задано заранее. GPS использован для модели и для сравнения.
В режиме absolute сырые измерения JC02 обработаны как абсолютная дальность GRF-500.
Масштаб требует отдельной проверки. Результаты стенда не подтверждают готовность к полёту.</p>
</section></main></html>"""
    target = BASE/'index.html'
    analysis._write(target,page)
    files['index.html'] = target
    return files


def serve(files, port):
    """@brief Отдать разрешённые отчёты и видео с HTTP Range только локально.
    @param files Словарь разрешённых файлов. @param port Порт интерфейса ПК.
    """
    from flask import Flask, abort, send_file
    app = Flask(__name__,static_folder=None)

    @app.route('/',defaults={'path':'index.html'})
    @app.route('/<path:path>')
    def page(path):
        """@brief Получить конкретный файл. @param path Путь URL. @return Ответ HTTP."""
        if path not in files or not files[path].resolve().is_relative_to(BASE):
            abort(404)
        return send_file(files[path],conditional=True,max_age=0)

    app.run(host='127.0.0.1',port=port,use_reloader=False,debug=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tags',nargs='+')
    parser.add_argument('--refresh',action='store_true')
    parser.add_argument('--serve',action='store_true')
    parser.add_argument('--port',type=int,default=8123)
    args = parser.parse_args()
    allowed = build(args.tags,args.refresh)
    if args.serve:
        serve(allowed,args.port)
