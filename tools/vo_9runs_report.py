"""@file vo_9runs_report.py
@brief Собрать автономные графики и таблицы из полных повторов.
Запуск из корня проекта после прогона <префикс>_<алгоритм>_<день>
tools/webui/.venv/bin/python tools/vo_9runs_report.py --where board --tag solo
Для двух записей 3 декабря используйте --where pc --dec03 --tag dec03.
Для девяти аппаратных повторов и двух дополнительных ФК используйте --where board --with-dec03-phase.
Для пяти полётов только с ФК используйте --where board --usb-128.
"""
import argparse
import contextlib
import html
import io
import json
import re
from pathlib import Path

import numpy as np

import vo_hybrid_report as hr
from vo_benchmark import DECEMBER3_FLIGHTS

TOOLS = Path(__file__).resolve().parent  ##< Каталог шаблона и локальной копии Plotly.
WORK = TOOLS.parent / 'desktop/logs/klt_ccorr_dev'  ##< Единственная папка логов и страниц.
DAYS = {'04': hr.DECEMBER4_FLIGHT, '10': hr.DEFAULT_FLIGHT, '16': hr.DECEMBER16_FLIGHT}  ##< Эталоны.
MODES = ('phase', 'klt', 'ccorr')  ##< Порядок кривых и строк.
ZONES = tuple(f'S{i}' for i in range(1, 7))  ##< Отдельные зачётные участки.
SHARED = ('t', 'gx', 'gy', 'distance')  ##< Одна временная шкала и эталон для всех VO.
HEAD = ('Полёт', 'VO', 'Интервал', 'GPS, м', 'VO, м', 'Δ длины, %', 'RMSE, м / %',
        'Конец, м / %', 'Допуск 3 %', 'S1–S6', 'OK, %', 'Среднее, мс', 'p95, мс',
        '> 40 мс, %', 'RMSE по отсчётам, м / %')  ##< Столбцы HTML и Markdown.


def load_run(tag, where, day, mode, flight):
    """@brief Проверить происхождение повтора и объединить координаты с эталоном.
    @param tag Общий префикс каталогов.
    @param where Платформа pc или board.
    @param day День декабря либо идентификатор 022 или 023 для 03.12.
    @param mode Название алгоритма.
    @param flight Общая структура полёта, дополняется рядами очередного алгоритма.
    @return Ничего. При несовместимых шкалах построение прерывается.
    """
    name = f'{tag}_{mode}_{day}'
    run = WORK / 'runs' / name
    src = json.loads((run / 'summary.json').read_text(encoding='utf-8'))
    if (src['tag'] != name or src['flight'] != {**DAYS, **DECEMBER3_FLIGHTS}[day].name or src['mode'] != mode or
            not src['where'].startswith(where)):
        raise ValueError(f'{name} не соответствует заказанному полёту, алгоритму или платформе')
    if not src.get('legacy'):
        if mode == 'phase' and not src.get('phase_pairs'):
            raise ValueError(f'{name} не содержит счётчика измерений ФК')
        if mode != 'phase' and (src.get('phase_pairs') != 0 or not src.get('spatial', {}).get('valid')):
            raise ValueError(f'{name} не подтверждает независимую оценку сдвига')
    hr.WORK_ROOT = WORK
    with contextlib.redirect_stdout(io.StringIO()):
        data = hr.load_views(name, distance=True)
    flight['name'] = data['flight']
    flight.setdefault('runs', {})[mode] = dict(
        tag=name, host=src['where'], time=src['timestamp'], spatial=src.get('spatial'),
        frames=src['processed_frames'], seconds=src['wall_sec'],
        usb128=src.get('usb128', False), pace=src.get('pace'))
    views = flight.setdefault('views', {})
    for key in ('FULL', *ZONES, 'ALL'):
        v = data['views'][key]
        out = views.setdefault(key, {**{k: v[k] for k in SHARED}, 'series': {}})
        if any(out[k] != v[k] for k in SHARED):
            raise ValueError(f'Несовпадение эталона GPS или времени в {name}, {key}')
        # На одинаковых узлах интеграла считаем вторую метрику с равными весами.
        dx = np.subtract(v['vx'], v['gx'])
        dy = np.subtract(v['vy'], v['gy'])
        samples = np.sqrt(np.cumsum(dx*dx + dy*dy) / np.arange(1, len(dx)+1))
        stats = v['stats']
        stats['sample_m'] = float(samples[-1])
        stats['sample_pct'] = 100 * float(samples[-1]) / v['distance'][-1] if v['distance'][-1] else None
        out['series'][mode] = dict(x=v['vx'], y=v['vy'], integral=v['rmse'],
                                   samples=samples.round(6).tolist(), stats=stats)
    print(f'Проверен {name}', flush=True)


def rows(flights, intervals):
    """@brief Общая таблица результатов для двух форматов отчёта.
    @param flights Набор полётов с сериями VO.
    @param intervals Перечень выводимых интервалов.
    @return Итератор строк, все величины округлены только для показа.
    """
    for day, flight in flights.items():
        for mode in flight['runs']:
            views = flight['views']
            passed = sum(views[z]['series'][mode]['stats']['pass_3pct'] for z in ZONES)
            for key in intervals:
                s = views[key]['series'][mode]['stats']
                pct = '—' if s['sample_pct'] is None else f"{s['sample_pct']:.2f}"
                label = f'03.12 · {day}' if day in DECEMBER3_FLIGHTS else f'{day}.12'
                yield (label, mode, key, f"{s['gps_m']:.2f}", f"{s['vo_m']:.2f}",
                       f"{s['len_err_pct']:+.2f}", f"{s['rmse_m']:.2f} / {s['rmse_pct']:.2f}",
                       f"{s['end_err_m']:.2f} / {s['end_err_pct']:.2f}",
                       'PASS' if s['pass_3pct'] else 'FAIL', f'{passed}/6' if key == 'FULL' else '—',
                       f"{s['ok_pct']:.2f}", f"{s['ms_mean']:.3f}", f"{s['ms_p95']:.3f}",
                       f"{100*s['over_40ms']/s['frames']:.2f}", f"{s['sample_m']:.2f} / {pct}")


def table(flights, intervals, markdown=False):
    """@brief Разметить таблицу без пересчёта официальных метрик.
    @param flights Выбранные полёты.
    @param intervals Список интервалов.
    @param markdown Для отчёта в docs использовать Markdown.
    @return Текст таблицы.
    """
    body = rows(flights, intervals)
    if markdown:
        return '\n'.join('| ' + ' | '.join(r) + ' |' for r in [HEAD, ['---']*len(HEAD), *body])
    header = ''.join(f'<th>{c}</th>' for c in HEAD)
    lines = []
    for row in body:
        fields = ''.join(f'<td>{html.escape(c)}</td>' for c in row)
        lines.append(f'<tr class="{row[8]}">{fields}</tr>')
    return f'<table><thead><tr>{header}</tr></thead><tbody>{"".join(lines)}</tbody></table>'


def page(path, template, flights, where):
    """@brief Записать самодостаточную страницу с локальной Plotly.
    @param path Итоговое имя HTML.
    @param template Шаблон со встроенной библиотекой.
    @param flights Сравниваемые полёты или единственный повтор.
    @param where Платформа.
    @return Ничего.
    """
    payload = json.dumps(flights, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
    text = template.replace('__HOST__', 'ПК' if where == 'pc' else 'RV1106')
    independent = any(r['spatial'] for f in flights.values() for r in f['runs'].values())
    detail = ('ФК, KLT и CCORR независимо измеряют обе координаты сдвига. В KLT и CCORR вызовов ФК нет.'
              if independent else 'Показаны исходные методы без дополнительной взаимной проверки сдвига.')
    if all(set(f['runs']) == {'phase'} for f in flights.values()):
        detail = 'Обе координаты сдвига рассчитаны методом фазовой корреляции.'
        if all(f['runs']['phase']['usb128'] for f in flights.values()):
            detail = ('ПК уменьшает кадр до 128×72 и находит пятно лазера. '
                      'RV1106 выполняет ортопроекцию, ФК 64×36 и расчёт перемещения. '
                      'Время обработки на плате исключает подготовку на ПК и передачу по USB. '
                      'FPS измерен по стартам расчёта на плате за всю запись.')
    elif any(set(f['runs']) == {'phase'} for f in flights.values()):
        detail += ' Для записей от 3 декабря выполнена только ФК.'
    text = text.replace('__DETAIL__', detail)
    text = text.replace('__FULL__', table(flights, ('FULL',))).replace('__ZONES__', table(flights, ZONES))
    path.write_text(text.replace('__FLIGHTS__', payload.replace('<', r'\u003c')), encoding='utf-8')


def render(flights, where, folder):
    """@brief Записать сводный отчёт и выделить отдельную страницу каждого прогона.
    @param flights Проверенные полёты.
    @param where Платформа.
    @param folder Каталог графиков.
    @return Путь к сводному отчёту.
    """
    script = (TOOLS / 'vendor/plotly-2.35.2.min.js').read_text(encoding='utf-8')
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf-8').replace('__PLOTLY__', script)
    folder.mkdir(parents=True, exist_ok=True)
    for day, flight in flights.items():
        for mode, run in flight['runs'].items():
            views = {k: dict(v, series={mode: v['series'][mode]}) for k, v in flight['views'].items()}
            single = {day: dict(name=flight['name'], runs={mode: run}, views=views)}
            page(folder / f'report_{where}_{mode}_{day}.html', template, single, where)
        if DECEMBER3_FLIGHTS.keys() & flights.keys():
            page(folder / f'{day}.html', template, {day: flight}, where)
    path = folder / ('index.html' if DECEMBER3_FLIGHTS.keys() & flights.keys()
                     else f'report_9runs_{where}.html')
    page(path, template, flights, where)
    return path


def markdown_report(flights, tag):
    """@brief Подготовить сводку аппаратных измерений для docs/research.
    @param flights Девять результатов платы.
    @param tag Префикс имён прогонов.
    @return Текст отчёта с условиями измерений.
    """
    sources = []
    for flight in flights.values():
        sources.append(f"\n### {flight['name']}\n")
        for run in flight['runs'].values():
            line = (f"- `{run['tag']}` · {run['host']} · {run['time']} · {run['frames']} кадров · "
                    f"{run['frames'] / run['seconds']:.2f} кадр/с с передачей по сети")
            if run['spatial']:
                counts = run['spatial']
                line += f" · принято пар {counts['valid']} из {counts['pairs']} · вызовов ФК {counts['phase_pairs']}"
            sources.append(line)
    return f"""# RV1106. Сравнение фазовой корреляции, KLT и CCORR

Все три метода самостоятельно измеряют обе координаты сдвига. KLT использует
четыре окна LK, CCORR ищет максимум пространственной нормированной корреляции.
Для каждого прогона KLT и CCORR проверен нулевой счётчик вызовов ФК.
Статистика пар учитывает попытки с резервной опорой до окончательного выбора шага.

По каждому полёту проверены кадры и метки экспозиций. GPS служит эталоном при оценке
готовых координат. Масштаб равен единице. FULL совмещает начало и направление один раз
на весь активный маршрут. Каждый участок S1–S6 совмещён заново независимо от FULL.

PASS требует одновременно RMSE и конечную ошибку не выше 3 % пути GPS данного интервала.
Основная RMSE рассчитана по времени с интегрированием квадрата ошибки между узлами.
Последний столбец показывает вариант с равным весом каждого узла общей шкалы кадров и GPS.
Для него использованы координаты графика с точностью 0,0001 м. Среднее и p95 взяты из
покадровых замеров VO на плате. Доля кадров дольше 40 мс рассчитана для каждой строки.

## Активный маршрут

{table(flights, ('FULL',), True)}

## Независимые участки

{table(flights, ZONES, True)}

## Файлы и воспроизведение

Из корня проекта запустите
`tools/webui/.venv/bin/python tools/vo_9runs_report.py --where board --tag {tag}`.
В папке `desktop/logs/klt_ccorr_dev/` откройте `report_9runs_board.html`
или отдельную страницу `report_board_<алгоритм>_<день>.html`.
Исходные измерения находятся в подкаталогах `runs/`.
{chr(10).join(sources)}
"""


def main():
    """@brief Сгенерировать отчёт только после проверки всех повторов серии. @return Ничего."""
    parser = argparse.ArgumentParser(description='Траектории GPS и VO по аппаратным повторам или расчётам ПК')
    parser.add_argument('--where', choices=('pc', 'board'), required=True)
    parser.add_argument('--tag', default=None, help='Префикс каталогов <префикс>_<алгоритм>_<день>')
    series = parser.add_mutually_exclusive_group()
    series.add_argument('--dec03', action='store_true', help='Показать полёты 022 и 023 от 3 декабря')
    series.add_argument('--usb-128', action='store_true', help='Пять аппаратных повторов ФК 128×72')
    series.add_argument('--with-dec03-phase', action='store_true',
                        help='Добавить к девяти прогонам на плате только ФК от 3 декабря')
    args = parser.parse_args()
    if args.usb_128:
        if args.where != 'board':
            parser.error('--usb-128 требует --where board')
        args.tag = args.tag or 'usb128'
    if args.with_dec03_phase and args.where != 'board':
        parser.error('--with-dec03-phase применяется к --where board')
    if args.dec03 and not args.tag:
        args.tag = 'dec03'
    if args.tag is None:
        args.tag='auto' if args.where=='pc' else 'solo'
    if not re.fullmatch(r'[A-Za-z0-9_-]+', args.tag):
        parser.error('Префикс должен быть именем без пути')
    flights = {day: {} for day in (DECEMBER3_FLIGHTS if args.dec03 else DAYS)}
    if args.with_dec03_phase or args.usb_128:
        for day in DECEMBER3_FLIGHTS:
            flights[day] = {}
    for day, flight in flights.items():
        phase_only = args.usb_128 or (args.with_dec03_phase and day in DECEMBER3_FLIGHTS)
        modes = ('phase',) if phase_only else MODES
        for mode in modes:
            load_run(args.tag, args.where, day, mode, flight)
            run = flight['runs'][mode]
            if args.usb_128 and not (run['usb128'] and run['pace']):
                raise ValueError(f'Нет подтверждения USB 128×72 и такта платы для {day}')
    if args.usb_128:
        print(render(dict(sorted(flights.items())), args.where, WORK / 'public/phase128'))
        return
    folder = WORK / 'public' / f'dec03_{args.where}' if args.dec03 else WORK
    if args.with_dec03_phase:
        folder = WORK / 'public' / 'usb17'
    report = render(flights, args.where, folder)
    if args.where == 'board' and not args.dec03 and not args.with_dec03_phase:
        (WORK / 'report_9runs.html').write_bytes(report.read_bytes())
        md = TOOLS.parent / 'docs/research/klt_ccorr_9runs_board.md'
        md.write_text(markdown_report(flights, args.tag), encoding='utf-8')
        print(md)
    print(report)


if __name__ == '__main__':
    main()
