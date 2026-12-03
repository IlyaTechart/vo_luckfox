"""@file test_flight_timing.py
@brief Проверки точного индекса видео и синхронизации измерений контроллера на ПК.
"""
import sys
from pathlib import Path
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'webui'))
from flight_timing import recorded_frames, measurement_time, interpolate


class TimingTests(unittest.TestCase):
    """@brief Пропуски кадров не должны сдвигать временную привязку."""

    def test_confirmed_index(self):
        """@brief Пропущенный кодером кадр rec=1 исключается по подтверждению записи."""
        with tempfile.TemporaryDirectory() as name:
            path=Path(name)
            frames=[{'frame':str(i),'rec':'1','capture_ns':str(i*1000)} for i in range(4)]
            self.assertEqual(len(recorded_frames(path,[dict(frame=str(i),rec='1') for i in range(4)])),4)
            with self.assertRaises(ValueError): recorded_frames(path,frames)
            index=path/'video_index.csv'
            index.write_text('video_index,frame,capture_ns\n0,0,0\n1,2,2000\n2,3,3000\n')
            self.assertEqual([r['frame'] for r in recorded_frames(path,frames)],['0','2','3'])
            index.write_text('video_index,frame,capture_ns\n0,0,1\n')
            with self.assertRaises(ValueError): recorded_frames(path,frames)

    def test_encoder_tail_after_torn_log(self):
        """@brief Кодер подтверждает хвост видео, внутренние дыры и обратное время недопустимы."""
        with tempfile.TemporaryDirectory() as name:
            path = Path(name)
            index = path/'video_index.csv'
            frames = [dict(frame='0', capture_ns='10'), dict(frame='2', capture_ns='30')]
            header = 'video_index,frame,capture_ns\n'
            index.write_text(header+'0,0,10\n1,2,30\n2,3,40\n')
            confirmed = recorded_frames(path,frames,index_tail=True)
            self.assertEqual(confirmed[-1],dict(frame='3',capture_ns='40',t=str(40e-9)))
            with self.assertRaises(ValueError):
                recorded_frames(path,frames)
            for extra in ('1,1,20\n','1,3,9\n'):
                index.write_text(header+'0,0,10\n'+extra)
                with self.assertRaises(ValueError):
                    recorded_frames(path,frames,index_tail=True)

    def test_independent_capture(self):
        """@brief Снимок VO может отсутствовать в начале, середине и конце видео."""
        with tempfile.TemporaryDirectory() as name:
            path = Path(name)
            (path/'video_index.csv').write_text('video_index,frame,capture_ns,camera_sequence\n'
                '0,0,100,3\n1,1,200,4\n2,3,400,6\n3,5,600,8\n4,6,700,9\n')
            frames = [dict(frame=str(i), capture_ns=str(100*(i+1)), mode='OK') for i in (1, 2, 5)]
            rows = recorded_frames(path, frames)
            self.assertEqual([r['frame'] for r in rows], ['0','1','3','5','6'])
            self.assertEqual([r.get('mode') for r in rows], [None,'OK',None,'OK',None])
            frames[0]['capture_ns'] = '400'
            with self.assertRaises(ValueError):
                recorded_frames(path, frames)

    def test_source_clock(self):
        """@brief Используется время измерения, а не задержанное получение; UTC не путается с boot."""
        self.assertEqual(measurement_time({'t':'100'}),100)
        row={'t':'100','source_us':'120000000','source_clock':'boot','sync_valid':'1','sync_offset_s':'20.1'}
        self.assertAlmostEqual(measurement_time(row),99.9)
        row['source_clock']='utc'
        self.assertIsNone(measurement_time(row))
        row['source_clock']='boot'; row['sync_valid']='0'
        self.assertIsNone(measurement_time(row))

    def test_interpolation(self):
        """@brief Углы проходят через ±180, разрывы и перезагрузки не интерполируются."""
        values=[(1.,'0',[179.]),(1.1,'0',[-179.])]
        self.assertAlmostEqual(interpolate(values,1.05,.2,True)[0],180)
        self.assertIsNone(interpolate(values,.9,.2))
        self.assertIsNone(interpolate(values,1.05,.05))
        values[1]=(1.1,'1',[-179.])
        self.assertIsNone(interpolate(values,1.05,.2))
