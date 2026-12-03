"""Exercise the firmware C encoder against the independent Python decoder."""
import importlib.util
from pathlib import Path
import random
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('decoder', ROOT / 'python/decode_mlx.py')
decoder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(decoder)


class PacketTests(unittest.TestCase):
    def test_c_encoder(self):
        rng = random.Random(42)
        vectors = [(0, 0, 0, 0, 0), (2047, 524287, 524287, 524287, 4300),
                   (2048, 1, 8192, 262144, 2999), (2049, 123, 456, 789, 4350)]
        vectors += [(rng.randrange(4096), rng.randrange(1 << 20),
                     rng.randrange(1 << 20), rng.randrange(1 << 20),
                     rng.randrange(2800, 4500)) for _ in range(100)]
        rows = ',\n'.join('{' + ','.join(map(str, v)) + '}' for v in vectors)
        source = '''#include <stdio.h>
#include "sensor_packet.h"
int main(void) {
unsigned v[][5] = {ROWS};
for (unsigned i=0; i<sizeof(v)/sizeof(v[0]); ++i) {
struct sensor_packet p;
pack_sensor_packet(&p,v[i][0],v[i][1],v[i][2],v[i][3],encode_battery(v[i][4]));
if (fwrite(p.bytes,1,sizeof(p),stdout)!=sizeof(p)) return 1;
}
return 0;
}'''.replace('ROWS', rows)
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / 'test.c'
            exe = Path(tmp) / 'test'
            src.write_text(source)
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                            '-I', str(ROOT / 'src'), str(src), '-o', str(exe)], check=True)
            payload = subprocess.check_output([str(exe)])
        samples = decoder.decode_notification(payload)
        self.assertEqual(len(samples), len(vectors))
        for sample, (counter, green, red, ir, mv) in zip(samples, vectors):
            self.assertEqual(sample, dict(
                green=green & 0x7ffff, red=red & 0x7ffff, ir=ir & 0x7ffff,
                counter=counter & 0x7ff,
                object_temperature_raw=0, ambient_temperature_raw=0,
                battery_mv=3000 + ((max(3000, min(4300, mv))-3000+50)//100)*100))

    def test_invalid_length(self):
        for length in (1, 11, 13, 23):
            with self.assertRaises(ValueError):
                decoder.decode_notification(bytes(length))
        self.assertEqual(decoder.decode_notification(b''), [])


if __name__ == '__main__':
    unittest.main()
