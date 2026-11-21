"""@file test_flight_research.py
@brief Проверки времени кадров, пропусков телеметрии и знака фазовой корреляции.
Запуск: tools/webui/.venv/bin/python -m unittest discover -s tools/tests.
"""
import csv
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from flask import Flask

ROOT = Path(__file__).resolve().parents[2]  ##< Корень проекта.
sys.path.insert(0, str(ROOT/'tools/webui'))
import research


class FlightResearchTests(unittest.TestCase):
    """@brief Проверки данных и вычислительной части без подключения платы."""

    def test_live_ignores_unpublished_jpeg(self):
        """@brief Временный JPEG не обрывает MJPEG и не ломает счётчик готовых кадров."""
        with tempfile.TemporaryDirectory() as temp:
            task='a'*32
            path=Path(temp)/task
            path.mkdir()
            jpeg=b'\xff\xd8published\xff\xd9'
            (path/'out_000001.jpg').write_bytes(jpeg)
            (path/'out_000002.jpg.tmp.jpg').write_bytes(b'unfinished')
            (path/'sync.json').write_text(json.dumps({'video_times':[0,.1],'meta':[{},{}],
                'options':{'name':'test','unmatched_rows':0}}))
            (path/'result.csv').write_text('index,t,x_m,y_m,algorithm,status\n0,10,0,0,masked,INIT\n1,10.1,1,0,masked,OK\n')
            app=Flask(__name__)
            app.register_blueprint(research.bp)
            with patch.object(research,'CACHE',Path(temp)),patch.object(research,'STATE',{'running':False,'id':task}), \
                 patch.object(research,'LIVE_CACHE',{}),patch.object(research,'rows',return_value=[]), \
                 patch.object(research,'compare_distance',return_value={'available':False}):
                client=app.test_client()
                response=client.get('/research-live/'+task+'.mjpg')
                self.assertEqual(response.status_code,200)
                self.assertIn(jpeg,response.data)
                self.assertNotIn(b'unfinished',response.data)
                snapshot=client.get('/api/research/live/'+task).get_json()
                self.assertEqual(snapshot['frame'],1)
                self.assertEqual(snapshot['video_time'],0)

    def test_cache_cleanup(self):
        """@brief Очистка ограничена кэшем; работает по ID/целиком и блокируется во время расчёта."""
        app = Flask(__name__)
        app.register_blueprint(research.bp)
        with tempfile.TemporaryDirectory() as temp:
            cache = Path(temp)/'cache'
            cache.mkdir()
            video = Path(temp)/'video.mp4'
            video.write_bytes(b'original')
            ids = ['a'*32,'b'*32]
            for task in ids:
                (cache/task).mkdir()
                (cache/task/'000001.png').write_bytes(b'frame')
            (cache/('c'*32)).symlink_to(Path(temp),target_is_directory=True)
            (cache/'unrelated').mkdir()
            with patch.object(research,'CACHE',cache),patch.object(research,'STATE',
                    {'running':True,'id':ids[0],'result':{}}):
                client = app.test_client()
                self.assertEqual(client.post('/api/research/cache/clear',json={'all':True}).status_code,409)
                self.assertTrue((cache/ids[0]).exists())
                research.STATE['running'] = False
                self.assertEqual(client.post('/api/research/cache/clear',json={'id':'../video.mp4'}).status_code,400)
                response = client.post('/api/research/cache/clear',json={'id':ids[0]})
                self.assertEqual(response.status_code,200)
                self.assertEqual(response.get_json()['removed'],[ids[0]])
                self.assertIsNone(research.STATE['id'])
                self.assertTrue((cache/ids[1]).exists())
                self.assertEqual(client.post('/api/research/cache/clear',json={'all':True}).status_code,200)
                self.assertFalse((cache/ids[1]).exists())
                self.assertTrue((cache/'unrelated').exists())
                self.assertEqual(video.read_bytes(),b'original')
                self.assertEqual(client.post('/api/research/cache/clear',json={'all':True}).status_code,200)

    def test_time_sampling(self):
        """@brief Выбор по времени плеера: границы, переменный fps, отсутствие повторов и неверные N."""
        self.assertEqual(research.sample_frames([0,.1,.2,.3,.4,.5],.6,.1,.5,3),[1,3,5])
        times = [0,.01,.02,.03,.9,1]
        indices = research.sample_frames(times,1.1,0,1,5)
        self.assertEqual(indices,[0,2,3,4,5])
        self.assertEqual(research.sample_frames(times,1.1,0,1,6),list(range(6)))
        for start,end,n in [(1,0,2),(-1,.5,2),(0,2,2),(0,.02,4),(0,.001,2),(0,1,1)]:
            with self.assertRaises(ValueError):
                research.sample_frames(times,1.1,start,end,n)

    def test_phase_summary(self):
        """@brief Итоги до 10 м исключают первый кадр и неизвестную/слишком большую высоту."""
        base = dict(response=.3,phase_ms=2,klt_ms=4,phase_dx=1,phase_dy=0)
        data = [dict(base,index=i,height=h) for i,h in enumerate([1,None,10,10.1,2])]
        summary = research.phase_summary(data,{'response':.2})
        self.assertEqual(summary['frames'],2)
        self.assertEqual(summary['height_max'],10)
        self.assertEqual(summary['confident'],2)
        self.assertEqual(summary['phase_ms_avg'],2)

    @unittest.skipUnless(shutil.which('ffmpeg') and (ROOT/'desktop/build/flight_research').is_file(),
                         'Нужны ffmpeg и собранный flight_research')
    def test_interval_pipeline(self):
        """@brief Настоящий MP4: нужные кадры, время плеера и отдельное время платы попадают в результат/CSV."""
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/'001_1116_1200'
            path.mkdir()
            subprocess.run(['ffmpeg','-v','error','-f','lavfi','-i','testsrc2=size=320x180:rate=10',
                            '-t','1','-c:v','libx264','-pix_fmt','yuv420p',str(path/'video.mp4')],check=True)
            with open(path/'frames.csv','w') as f:
                writer = csv.writer(f)
                writer.writerow(['frame','t','rec','mav_age_ms','roll_deg','pitch_deg','yaw_deg','alt_rel_m'])
                for i in range(20):
                    writer.writerow([i,10+i*.1,1 if i%2==0 else 0,0,0,0,0,10])
            app = Flask(__name__)
            app.register_blueprint(research.bp)
            with patch.object(research,'FLIGHTS',Path(temp)),patch.object(research,'CACHE',Path(temp)/'cache'):
                client = app.test_client()
                with patch.object(research.threading,'Thread') as thread:
                    response = client.post('/api/research/run',json={
                        'name':path.name,'start_sec':.2,'end_sec':.8,'count':3})
                    self.assertEqual(response.status_code,200,response.text)
                    args = thread.call_args.kwargs['args']
                research.run_task(*args)
                state = client.get('/api/research/state').get_json()
                self.assertFalse(state.get('error'),state)
                fr = state['result']['frames']
                self.assertEqual([r['video_frame'] for r in fr],list(range(2,9)))
                self.assertEqual([r['video_time'] for r in fr],[.2,.3,.4,.5,.6,.7,.8])
                self.assertEqual([r['frame'] for r in fr],list(range(4,17,2)))
                self.assertEqual([r['t'] for r in fr],[10.4,10.6,10.8,11,11.2,11.4,11.6])
                self.assertTrue(state['result']['options']['core'])
                self.assertTrue(state['result']['options']['stream_video'])
                self.assertFalse((Path(temp)/'cache'/state['id']/'000003.png').exists())
                with client.get(f'/researchfile/{state["id"]}/out_000003.jpg') as response:
                    self.assertEqual(response.status_code,200)
                csv_result = research.rows(Path(temp)/'cache'/state['id']/'result.csv')
                self.assertEqual(csv_result[-1]['video_time'],'0.8')
                for body in [{'start_sec':.8,'end_sec':.2,'count':2},
                             {'start_sec':0,'end_sec':2,'count':2}]:
                    response = client.post('/api/research/run',json={'name':path.name,**body})
                    self.assertEqual(response.status_code,400)
                # Разбивка независима от диапазона исследования: 3 подряд с 0,1 с, без KLT.
                with patch.object(research.threading,'Thread') as thread:
                    response = client.post('/api/research/frames',json={
                        'name':path.name,'start_sec':.1,'count':3})
                    self.assertEqual(response.status_code,200,response.text)
                    args = thread.call_args.kwargs['args']
                research.run_task(*args)
                state = client.get('/api/research/state').get_json()
                self.assertFalse(state.get('error'),state)
                self.assertNotIn('result',state)
                self.assertEqual([r['video_frame'] for r in state['breakdown']['frames']],[1,2,3])
                self.assertFalse((Path(temp)/'cache'/state['id']/'result.csv').exists())
                response = client.post('/api/research/frames',json={
                    'name':path.name,'start_sec':.8,'count':3})
                self.assertEqual(response.status_code,400)

    @unittest.skipUnless(shutil.which('ffmpeg') and (ROOT/'desktop/build/flight_research').is_file(),
                         'Нужны ffmpeg и собранный flight_research')
    def test_height_hysteresis(self):
        """@brief Колебания у порога и пропуски высоты сохраняют диапазон; обе границы переключают его."""
        heights = [None,5,4.1,4,3.9,5,6,6.1,None,5,3.9,None,5.2,6.1]
        low = [False,False,False,False,True,True,True,False,False,False,True,True,True,False]
        with tempfile.TemporaryDirectory() as d:
            subprocess.run(['ffmpeg','-v','error','-f','lavfi','-i','testsrc=size=320x180',
                            '-frames:v','1',d+'/000001.png'],check=True)
            for i in range(2,len(heights)+1):
                shutil.copyfile(d+'/000001.png',d+f'/{i:06d}.png')
            with open(d+'/meta.csv','w') as f:
                writer = csv.writer(f)
                writer.writerow(['t','roll','yaw','pitch','alt','ax','ay','az','gx','gy','gz','frame'])
                for i,h in enumerate(heights):
                    writer.writerow([i/30,0,0,0,h]+[None]*6+[i])
            args = ['height','5','128','.2','0','0','0','1','1','1','20.6','0','0','.3','.03',
                    '320','.0001','1.5','0','0','phase','klt']
            # Проверяем и обычное, и обратное назначение алгоритмов диапазонам.
            for algorithms in [('phase','klt'),('klt','phase')]:
                args[-2:] = algorithms
                subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args,check=True,capture_output=True)
                result = research.rows(Path(d)/'result.csv')
                self.assertEqual([r['algorithm'] for r in result],
                                 [algorithms[0] if v else algorithms[1] for v in low])
                for i,h in enumerate(heights):
                    if h is None:
                        self.assertEqual(result[i]['status'],'NO_HEIGHT')
                        self.assertEqual(float(result[i]['dx']),0)

    def test_telemetry_gaps_and_offset(self):
        """@brief Свежие углы выбираются по времени; обрыв не превращается в нулевые углы."""
        fr = [{'frame':'10','t':'1','mav_age_ms':'10','roll_deg':'2','pitch_deg':'3',
               'yaw_deg':'4','alt_rel_m':'5'},
              {'frame':'12','t':'2','mav_age_ms':'500','roll_deg':'2','pitch_deg':'3',
               'yaw_deg':'4','alt_rel_m':'5'}]
        data = research.telemetry(fr,fr,0,Path('/tmp'),'')
        self.assertEqual(data[0], [1,2,4,3,5]+[None]*6+[10])
        self.assertEqual(data[1][1:11], [None]*10)
        self.assertEqual(data[1][-1], 12)
        self.assertIsNone(research.telemetry(fr[:1],fr,.3,Path('/tmp'),'')[0][1])
        self.assertEqual(research.telemetry(fr[1:],fr,-1,Path('/tmp'),'')[0][1],2)

    @unittest.skipUnless(shutil.which('ffmpeg') and (ROOT/'desktop/build/flight_research').is_file(),
                         'Нужны ffmpeg и собранный flight_research')
    def test_translation_and_missing_height(self):
        """@brief Известный сдвиг даёт обратное движение камеры; без высоты путь по высоте стоит."""
        w,h = 960,540
        rng = random.Random(5)
        texture = rng.randbytes(w*h)
        # Новое изображение сдвинуто вправо на 12 px и вниз на 6 px, края циклические.
        shifted = b''.join(texture[((y-6)%h)*w:((y-6)%h+1)*w][-12:] +
                           texture[((y-6)%h)*w:((y-6)%h+1)*w][:-12] for y in range(h))
        with tempfile.TemporaryDirectory() as d:
            for i,image in enumerate((texture,shifted),1):
                subprocess.run(['ffmpeg','-v','error','-f','rawvideo','-pix_fmt','gray','-s',f'{w}x{h}',
                                '-i','pipe:0','-frames:v','1',f'{d}/{i:06d}.png'],input=image,check=True)
            meta = Path(d)/'meta.csv'
            meta.write_text('t,roll,yaw,pitch,alt,ax,ay,az,gx,gy,gz,frame\n'
                            '0,0,0,0,10,,,,,,,0\n0.033,0,0,0,10,,,,,,,1\n')
            args = ['phase','5','128','.2','0','0','0','1','1','1','20.6','.3','0','.3','.03',
                    '320','.0001','1.5','0','0','phase','klt']
            env = dict(os.environ,VO_PHASE_MIN_PSR='40')
            subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args,check=True,capture_output=True,env=env)
            result = research.rows(Path(d)/'result.csv')[-1]
            self.assertAlmostEqual(float(result['phase_dx']),-12,delta=2)
            self.assertAlmostEqual(float(result['phase_dy']),-6,delta=2)
            self.assertAlmostEqual(float(result['masked_dx']),-12,delta=2)
            self.assertAlmostEqual(float(result['masked_dy']),-6,delta=2)
            self.assertEqual(float(result['masked_overlap']),1)
            self.assertEqual(float(result['masked_crop']),1)
            self.assertEqual(result['masked_status'],'OK')
            # Новый режим читает пиксели на стороне вычислителя, по сети идут только метаданные.
            raw = Path(d)/'decoded.gray'
            raw.write_bytes(texture+shifted)
            # Как во «Стенде»: сырые кадры на плату, обратно снимок трекера; JPEG создаёт ПК.
            with raw.open('rb') as stream:
                server = subprocess.Popen([str(ROOT/'desktop/build/flight_research'),'--listen-raw'],
                                          stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,env=env)
                try:
                    subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args+['--board-stream','127.0.0.1'],
                                   stdin=stream,check=True,capture_output=True,timeout=15)
                    self.assertEqual(server.wait(timeout=5),0)
                    streamed=research.rows(Path(d)/'result.csv')[-1]
                    for key in ['phase_dx','masked_dx','x_m','raw_camera_dx']:
                        self.assertEqual(streamed[key],result[key])
                    self.assertGreater((Path(d)/'out_000002.jpg').stat().st_size,100)
                finally:
                    if server.poll() is None:
                        server.terminate()
                        server.wait(timeout=5)
            with raw.open('rb') as stream:
                server = subprocess.Popen([str(ROOT/'desktop/build/flight_research'),'--listen-video'],
                                          stdin=stream,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,env=env)
                try:
                    subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args+['--board-video','127.0.0.1'],
                                   check=True,capture_output=True,timeout=15)
                    self.assertEqual(server.wait(timeout=5),0)
                    local_video = research.rows(Path(d)/'result.csv')[-1]
                    self.assertEqual(local_video['phase_dx'],result['phase_dx'])
                    self.assertEqual(local_video['x_m'],result['x_m'])
                finally:
                    if server.poll() is None:
                        server.terminate()
                        server.wait(timeout=5)
            # Тот же протокол ПК↔вычислитель проверяем локально, без подключённой платы.
            server = subprocess.Popen([str(ROOT/'desktop/build/flight_research'),'--listen'],
                                      stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            try:
                subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args+['--board','127.0.0.1'],
                               check=True,capture_output=True,timeout=15)
                self.assertEqual(server.wait(timeout=5),0)
                remote_result = research.rows(Path(d)/'result.csv')[-1]
                self.assertEqual(remote_result['phase_dx'],result['phase_dx'])
                self.assertEqual(remote_result['response'],result['response'])
                self.assertTrue((Path(d)/'out_000002.jpg').is_file())
            finally:
                if server.poll() is None:
                    server.terminate()
                    server.wait(timeout=5)
            # Отказ от рисования не должен менять измерения и накопленный путь.
            server = subprocess.Popen([str(ROOT/'desktop/build/flight_research'),'--listen'],
                                      stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
            try:
                subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args+['--board','127.0.0.1','--metrics-only'],
                               check=True,capture_output=True,timeout=15)
                self.assertEqual(server.wait(timeout=5),0)
                metrics = research.rows(Path(d)/'result.csv')[-1]
                for key in ['dx','dy','x_m','y_m','response','klt_status']:
                    self.assertEqual(metrics[key],remote_result[key])
            finally:
                if server.poll() is None:
                    server.terminate()
                    server.wait(timeout=5)
            args[0] = 'height'
            meta.write_text(meta.read_text().replace(',10,',',,'))
            subprocess.run([str(ROOT/'desktop/build/flight_research'),d]+args,check=True,capture_output=True)
            result = research.rows(Path(d)/'result.csv')[-1]
            self.assertEqual(result['status'],'NO_HEIGHT')
            self.assertEqual(float(result['x_px']),0)


if __name__ == '__main__':
    unittest.main()
