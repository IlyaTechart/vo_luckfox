"""@file flight_bin_test.py
@brief Проверка обратимости VOFLBIN и аварийного хвоста. Запуск через CTest.
"""
from pathlib import Path
import subprocess
import sys
import tempfile

probe = Path(sys.argv[1]).resolve()
decoder = Path(__file__).resolve().parents[1] / 'tools/flight_unpack.py'


sys.path.insert(0, str(decoder.parent))
from flight_unpack import schema
template, kinds = schema(b'%d%% %%llu %zu\0')[0]
assert kinds == [b'd', b'u'] and template % (50, 4) == b'50% %llu 4'


def run(folder, success=True):
    """@brief Запустить декодер. @param folder Папка. @param success Ожидаемый исход. @return Диагностика."""
    result = subprocess.run([sys.executable, decoder, folder], capture_output=True, text=True)
    assert (result.returncode == 0) == success, result
    return result.stderr


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    old = root/'csv'
    old.mkdir()
    subprocess.run([probe, old, '0', '0'], check=True)
    for period in ('0', '5000'):
        folder = root/period
        folder.mkdir()
        subprocess.run([probe, folder, '1', period], check=True)
        assert sorted(p.name for p in folder.iterdir()) == ['flight.bin', 'video.h265']
        log = folder/'flight.bin'
        data = log.read_bytes()
        assert not run(log)
        assert not run(folder)
        for f in old.iterdir():
            assert f.read_bytes() == (folder/f.name).read_bytes(), f.name
        (folder/'imu.csv').write_bytes(b'edited\n')
        (folder/'track.csv').unlink()
        assert '--force' in run(folder, False)
        assert not (folder/'track.csv').exists()
        assert (folder/'imu.csv').read_bytes() == b'edited\n'
        subprocess.run([sys.executable, decoder, folder, '--force'], check=True)
        for blob in (data[:-10], data[:-8], data[:-8]+bytes(8192), data[:len(data)//2]):
            cut = Path(tempfile.mkdtemp(dir=tmp))
            (cut/'flight.bin').write_bytes(blob)
            assert 'оборвана' in run(cut)
            for f in cut.iterdir():
                if f.name != 'flight.bin':
                    assert (old/f.name).read_bytes().startswith(f.read_bytes())
        for blob in (data[:7]+b'\x02'+data[8:], data+b'x', data[:3000]+bytes([data[3000]^1])+data[3001:]):
            bad = Path(tempfile.mkdtemp(dir=tmp))
            (bad/'flight.bin').write_bytes(blob)
            run(bad, False)
            assert len(list(bad.iterdir())) == 1
        (folder/'video.h265').write_bytes(b'12345')
        assert 'video.h265' in run(folder, False)
