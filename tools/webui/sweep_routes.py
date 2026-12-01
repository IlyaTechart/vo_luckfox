"""@file sweep_routes.py
@brief Запуск переборов по полётам и чтение сохранённых отчётов."""
import datetime
import json
import re
import shutil
import subprocess
import sys
import threading
import uuid
from flask import Blueprint, jsonify, request, send_from_directory
from flight_names import LOCAL_FLIGHT
from flight_sweep import ROOT, REPORTS, BINARY, settings, slots, save

SERIES = re.compile(r'\d{8}_\d{6}_[0-9a-f]{8}')


def routes(job):
    """@brief Зарегистрировать API переборов с обычным управлением группой процессов."""
    bp=Blueprint('flight_sweeps',__name__,url_prefix='/api/flight-sweeps')

    archive_lock = threading.Lock()

    @bp.get('')
    def catalog():
        """@brief Вернуть историю серий и число доступных логических CPU."""
        ids=sorted((d.name for d in REPORTS.glob('*') if SERIES.fullmatch(d.name)),reverse=True)
        active=job.name.split()[-1] if job.running() and job.name.startswith('Перебор полётов ') else None
        return jsonify(series=ids,active=active,workers=slots())

    @bp.post('')
    def start():
        """@brief Проверить план и запустить группу процессов в слоте перебора."""
        try:
            if not BINARY.is_file():
                raise ValueError('Соберите ПК-стенд')
            plan=settings(request.get_json())
        except (ValueError,TypeError,KeyError,OSError,subprocess.SubprocessError) as e:
            return jsonify(ok=False,msg=str(e)),400
        series=datetime.datetime.now().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]
        dest=REPORTS/series
        with archive_lock:
            dest.mkdir(parents=True)
            save(dest/'plan.json', plan)
            cmd=[sys.executable,'-u',str(ROOT/'tools/webui/flight_sweep.py'),str(dest)]
            if not job.start('Перебор полётов '+series,cmd,env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'},kind='sweep'):
                (dest/'plan.json').unlink()
                dest.rmdir()
                return jsonify(ok=False,msg='Уже выполняется перебор'),409
        return jsonify(ok=True,series=series,msg='Серия запущена')

    @bp.post('/<series>/stop')
    def stop(series):
        """@brief Остановить только выбранную текущую серию."""
        if job.name != 'Перебор полётов '+series or not job.running():
            return jsonify(ok=False,msg='Серия уже завершилась'),409
        job.stop()
        return jsonify(ok=True,msg='Серия остановлена')

    @bp.get('/<series>')
    def summary(series):
        """@brief Получить последний целиком опубликованный снимок прогресса."""
        with archive_lock:
            if not SERIES.fullmatch(series) or not (REPORTS/series).is_dir():
                return jsonify(msg='Серия не найдена'),404
            running=job.name=='Перебор полётов '+series and job.running()
            file=REPORTS/series/'summary.json'
            data=json.loads(file.read_text()) if file.exists() else dict(status='Запуск',results=[])
        if not running and data['status'] in ('Идёт','Запуск'):
            data.update(status='Прервано',message='Сохранены завершённые варианты.')
        return jsonify(**data,running=running)

    @bp.delete('/<series>', defaults={'key': None})
    @bp.delete('/<series>/results/<key>')
    def delete(series, key):
        """@brief Удалить архив серии либо один рассчитанный вариант и его артефакты.
        @param series идентификатор серии @param key ключ строки или None для всей серии.
        """
        if not SERIES.fullmatch(series):
            return jsonify(ok=False, msg='Серия не найдена'), 404
        directory = REPORTS / series
        with archive_lock:
            if directory.is_symlink() or not directory.is_dir():
                return jsonify(ok=False, msg='Серия не найдена'), 404
            if job.name == 'Перебор полётов '+series and job.running():
                return jsonify(ok=False, msg='Дождитесь завершения серии или остановите перебор'), 409
            if key is not None:
                summary_file = directory/'summary.json'
                if not re.fullmatch(rf'{LOCAL_FLIGHT.pattern}_\d+', key) or not summary_file.is_file():
                    return jsonify(ok=False, msg='Результат не найден'), 404
                data = json.loads(summary_file.read_text())
                remaining = [row for row in data['results'] if row['key'] != key]
                if len(remaining) == len(data['results']):
                    return jsonify(ok=False, msg='Результат не найден'), 404
                data.update(results=remaining, deleted=data.get('deleted', 0)+1)
                save(summary_file, data)
                for ext in ('.csv', '.json'):
                    (directory/(key+ext)).unlink(missing_ok=True)
                return jsonify(ok=True, msg='Результат удалён')
            # Одним переименованием исключаем серию из каталога до удаления файлов.
            removed = REPORTS / ('.deleted-'+series)
            directory.rename(removed)
        shutil.rmtree(removed)
        return jsonify(ok=True, msg='Серия удалена')

    @bp.get('/<series>/<artifact>')
    def artifact(series,artifact):
        """@brief Вернуть траектории или покадровый CSV выбранного варианта."""
        if not SERIES.fullmatch(series) or not re.fullmatch(rf'{LOCAL_FLIGHT.pattern}_\d+\.(csv|json)',artifact):
            return jsonify(msg='Файл не найден'),404
        return send_from_directory(REPORTS/series,artifact,as_attachment=artifact.endswith('.csv'))
    return bp
