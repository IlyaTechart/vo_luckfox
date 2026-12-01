"""@file test_flight_sweep.py
@brief Проверка воспроизводимости полётного перебора и метрик при потере измерений."""
import csv
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools/webui'))
import flight_sweep
import sweep_routes
from flask import Flask
from unittest.mock import Mock
import research
from sweep_metrics import evaluate


class SweepTests(unittest.TestCase):
    """@brief Контракты потока кадров и сравнения GPS, общие для всех вариантов."""

    def test_delete_archived_results(self):
        """@brief Удаление строки и серии ограничено архивом завершённых расчётов."""
        job = Mock()
        series = '20261121_123000_0123abcd'
        job.name = 'Перебор полётов '+series
        app = Flask(__name__)
        app.register_blueprint(sweep_routes.routes(job))
        client = app.test_client()
        api = '/api/flight-sweeps/'+series
        with tempfile.TemporaryDirectory() as temp, patch.object(sweep_routes, 'REPORTS', Path(temp)/'reports'):
            directory = sweep_routes.REPORTS/series
            directory.mkdir(parents=True)
            source = Path(temp)/'video.mp4'
            source.touch()
            keys = ['005_0101_1204_0', '005_0101_1204_1']
            flight_sweep.save(directory/'summary.json', dict(status='Готово',total=2,results=[dict(key=k) for k in keys]))
            for key in keys:
                for ext in ('.csv','.json'):
                    (directory/(key+ext)).touch()
            row_url = api+'/results/'+keys[0]
            job.running.return_value = True
            self.assertEqual(client.delete(row_url).status_code,409)
            self.assertEqual(client.delete(api).status_code,409)
            job.running.return_value = False
            self.assertEqual(client.delete(api+'/results/summary').status_code,404)
            self.assertEqual(client.delete(row_url).status_code,200)
            self.assertEqual(client.delete(row_url).status_code,404)
            state = client.get(api).get_json()
            self.assertEqual((state['deleted'],state['results']),(1,[dict(key=keys[1])]))
            for ext in ('.csv','.json'):
                self.assertFalse((directory/(keys[0]+ext)).exists())
                self.assertTrue((directory/(keys[1]+ext)).exists())
            self.assertEqual(client.delete(api).status_code,200)
            self.assertEqual(client.get('/api/flight-sweeps').get_json()['series'],[])
            self.assertTrue(source.exists())

    def test_dropped_position_kept_in_error(self):
        """@brief Удержание позиции при DROP вносит ошибку даже при полностью потерянной секунде."""
        grid = np.arange(3.)
        gps = np.column_stack([grid, grid*0])
        ref = (grid, gps, gps, np.array([True, True]), 0, 0, 0)
        rows = [dict(t=i/4, x_m=min(1,i/4), y_m=0, pc_ms=1, board_ms=10, lat_ms=14,
                     status='OK' if i<=4 else 'DROP') for i in range(9)]
        metrics, plot = evaluate(rows, ref)
        self.assertEqual(metrics['end_m'], 1)
        self.assertEqual(metrics['rmse'], .58)
        self.assertEqual(metrics['longest_s'], 1)
        self.assertEqual(metrics['gps_m'], 2)
        self.assertEqual(plot['vo'][-1], [1,0])

    @unittest.skipUnless(flight_sweep.BINARY.exists() and shutil.which('ffmpeg'), 'Нужны ПК-трекер и ffmpeg')
    def test_parallel_replay_matches_serial(self):
        """@brief 35 кадров проходят через несколько общих блоков с тем же результатом при 1 и 2 рабочих."""
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            flight = root/'001_0101_1200'
            flight.mkdir()
            subprocess.run(['ffmpeg','-v','error','-f','lavfi','-i','testsrc2=size=320x180:rate=30',
                            '-frames:v','35','-threads','1',str(flight/'video.mp4')], check=True)
            with (flight/'frames.csv').open('w') as stream:
                writer = csv.writer(stream)
                writer.writerow('frame t rec mav_age_ms roll_deg yaw_deg pitch_deg alt_rel_m'.split())
                for n in range(35):
                    writer.writerow([n,5+n/30,1,0,0,0,0,5])
            records = [dict(name=flight.name,start=0,end=None)]
            plans = dict(flights=records,modes=['phase'],widths=[64,64,128],responses=[.2])
            with patch.object(research,'FLIGHTS',root), patch.object(flight_sweep,'slots',return_value=2):
                snapshots = []
                for limit in (1,2):
                    plan = flight_sweep.settings(dict(plans,workers=limit))
                    self.assertEqual(len(plan['variants']), 2)
                    adaptive = flight_sweep.settings(dict(plans, workers=limit, response_auto=[0,12]))
                    self.assertEqual(len(adaptive['variants']), 4)
                    self.assertEqual({v['response_auto'] for v in adaptive['variants']}, {0,12})
                    out = root/str(limit)
                    out.mkdir()
                    flight_sweep.run_series(out,plan)
                    state = json.loads((out/'summary.json').read_text())
                    self.assertEqual(state['status'],'Готово')
                    self.assertEqual(len(state['results']),2)
                    snapshot = []
                    for file in sorted(out.glob('*.csv')):
                        with file.open() as source:
                            rows = list(csv.DictReader(source))
                        self.assertEqual(len(rows),35)
                        snapshot.append([{k:v for k,v in row.items() if k!='pc_ms'} for row in rows])
                    snapshots.append(snapshot)
                self.assertEqual(*snapshots)
