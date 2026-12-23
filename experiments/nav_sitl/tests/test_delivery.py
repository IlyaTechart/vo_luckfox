"""@file test_delivery.py
@brief Сверка доставки с потерями и повторяющимися значениями. Запуск через unittest discover.
"""
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from pymavlink.dialects.v20 import ardupilotmega as mav

BASE = Path(__file__).resolve().parents[1]  ##< Каталог стенда.
sys.path.insert(0,str(BASE))
import delivery


class TestDelivery(unittest.TestCase):
    """@brief Принятие сообщения отделено от помещения в очередь."""
    def test_packets(self):
        """@brief Проверить точные совпадения, пропуск, перестановку и неоднозначность."""
        with TemporaryDirectory(dir=BASE) as folder:
            out = Path(folder)
            source = mav.MAVLink(None)
            payload = bytearray()
            messages = []
            for i,x in enumerate([1.,2.,3.,3.]):
                msg = source.vision_position_delta_encode(1000000000+i*100000,100000,
                                                          [0,0,0],[x,0,0],90)
                payload.extend(msg.pack(source))
                messages.append((i*.1+.05,delivery.signature(100000,[0,0,0],[x,0,0],90)))
            (out/'delta.csv').write_text('t,sent\n0,1\n0.1,1\n0.2,1\n0.3,1\n')
            (out/'vo_wire.bin').write_bytes(payload)
            a = delivery.compare(out,messages)
            self.assertTrue(a['queue_matches'])
            self.assertEqual((a['wire'],a['matched'],a['ambiguous']),(4,2,2))
            self.assertAlmostEqual(a['p95_ms'],50.)
            b = delivery.compare(out,messages[1::-1])
            self.assertEqual((b['viso'],b['matched'],b['out_of_order']),(2,2,1))
