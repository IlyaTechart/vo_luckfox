"""@file test_sitl.py
@brief Статическая проверка локального SITL, запускать в unshare -Urn с поднятым lo.
"""
from pathlib import Path
import sys
import socket
from tempfile import TemporaryDirectory
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import sitl
from pymavlink.dialects.v20 import ardupilotmega as mav


def rest(t):
    """@brief Модель покоя. @param t Секунды видео. @return Кадр JSON."""
    return dict(velocity=[0,0,0],position=[0,0,0],attitude=[0,0,0],
                imu=dict(gyro=[0,0,0],accel_body=[0,0,-9.80665]))


class TestSITL(unittest.TestCase):
    """@brief Весь тест выполняется без физических устройств."""
    @unittest.skipUnless([name for _,name in socket.if_nameindex()]==['lo'],
                         'Для SITL нужен отдельный netns с loopback')
    def test_switch(self):
        """@brief Дать нулевые приращения с частотой 5 Гц."""
        parser = mav.MAVLink(None,srcSystem=1,srcComponent=197)
        counts = {}
        def bridge(t,us,conn):
            """@brief Приём и выдача UART. @param t Секунды. @param us Микросекунды. @param conn Сокет."""
            try:
                for msg in parser.parse_buffer(conn.recv(65536)) or []:
                    k = msg.get_type()
                    counts[k] = counts.get(k,0)+1
            except BlockingIOError:
                pass
            if us%200000==0 and us>4000000:
                packet = parser.vision_position_delta_encode(us,200000,[0,0,0],[0,0,0],85)
                conn.sendall(packet.pack(parser))
                parser.seq = (parser.seq+1)%256
        with TemporaryDirectory(dir=Path(sitl.__file__).parent) as folder:
            p=Path(folder)
            try:
                result = sitl.run(p,[-35.36,149.16,580],rest,0,18,[(2,8)],'switch',30,bridge)
                self.assertGreater(counts['HEARTBEAT'],10)
                self.assertFalse(result['differences'])
                self.assertEqual(result['exit_code'],0)
                self.assertTrue(any('using GPS' in msg and t<0 for t,msg in result['status']))
                self.assertTrue(any('fusing odometry' in msg for _,msg in result['status']))
                m=sitl.mavutil.mavlink_connection(str(next((p/'logs').glob('*.BIN'))))
                sources=[]
                gps=[]
                seen=set()
                try:
                    while (item:=m.recv_match(type=['XKFS','XKF4','VISO','XKFD','PM'])):
                        kind=item.get_type()
                        seen.add(kind)
                        if kind=='XKFS' and (not sources or item.SS!=sources[-1]):
                            sources.append(item.SS)
                        # XKF4.SS[13] меняется с задержкой, отдельного STATUSTEXT
                        # о возврате к GPS после смены SRC3 → SRC1 может не быть.
                        if kind=='XKF4' and item.TimeUS>=sitl.WARMUP*1000000:
                            flag=bool(item.SS & (1<<13))
                            if not gps or gps[-1]!=flag:
                                gps.append(flag)
                        if kind=='PM':
                            self.assertEqual(item.LR,400)
                finally:
                    m.close()
                self.assertEqual(sources,[0,2,0])
                self.assertEqual(gps,[True,False,True])
                self.assertEqual(seen,{'XKFS','XKF4','VISO','XKFD','PM'})
            except Exception:
                for x in ('sitl.log','sitl_status.json'):
                    if (p/x).exists():
                        print((p/x).read_text()[-2500:])
                raise


if __name__=='__main__':
    unittest.main()
