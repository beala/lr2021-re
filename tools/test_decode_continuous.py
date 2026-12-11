from pathlib import Path
import tempfile
import threading
import unittest
import numpy as np

from decode_continuous import decode_file, preamble_regions


class ContinuousFileTests(unittest.TestCase):
    def test_window_boundary_and_repeated_payloads(self):
        root = Path(__file__).resolve().parents[1] / 'captures/iter'
        data = b''.join((root / name).read_bytes() for name in ('c00.bin', 'c01.bin', 'c00.bin'))
        done = threading.Event()
        done.set()
        packets = []
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'iq.bin'
            path.write_bytes(data)
            result = decode_file(path, 250000 / 3, done, packets.append)
        # Third packet crosses the first two-second window's end. Repeated
        # payloads are preserved, while overlapping-window copies are removed.
        self.assertEqual(result['packets'], 3)
        self.assertEqual(packets[0]['payload'], packets[2]['payload'])
        self.assertNotEqual(packets[0]['payload'], packets[1]['payload'])
        self.assertLess(packets[0]['t_end_s'], packets[1]['t_end_s'])
        self.assertLess(packets[1]['t_end_s'], packets[2]['t_end_s'])

    def test_iq16_preserves_decoded_payload_and_sample_times(self):
        root = Path(__file__).resolve().parents[1] / 'captures/iter'
        data = (root / 'c00.bin').read_bytes()
        done = threading.Event()
        done.set()
        events = []
        with tempfile.TemporaryDirectory() as directory:
            for sample_format in ('iq8', 'iq16'):
                path = Path(directory) / 'iq.bin'
                path.write_bytes(data if sample_format == 'iq8' else
                                 (np.frombuffer(data, np.int8).astype('<i2') * 256).tobytes())
                packets = []
                result = decode_file(path, 250000 / 3, done, packets.append,
                                     sample_format=sample_format)
                self.assertEqual(result['packets'], 1)
                events.append(packets[0])
        self.assertEqual(events[0]['payload'], events[1]['payload'])
        self.assertEqual(events[0]['sample_end'], events[1]['sample_end'])


class PreambleRegionTests(unittest.TestCase):
    def test_sf11_bw250_preamble_is_found(self):
        fs, bw, sf = 1000000, 250000, 11
        chips = 1 << sf
        count = int(round(chips * fs / bw))
        t = np.arange(count) / fs
        up = np.exp(2j * np.pi * (-bw / 2 * t + 0.5 * bw * fs / count * t * t))
        carrier = np.exp(2j * np.pi * 3000 * np.arange(8 * count) / fs)
        rng = np.random.default_rng(2)
        noise = (rng.standard_normal(8 * count) + 1j * rng.standard_normal(8 * count)) * 0.02
        iq = np.concatenate([noise, np.tile(up, 8) * carrier, noise])
        raw = np.empty(2 * len(iq), '<i2')
        raw[0::2] = np.clip(iq.real * 20000, -32768, 32767)
        raw[1::2] = np.clip(iq.imag * 20000, -32768, 32767)
        regions = preamble_regions(raw.tobytes(), fs, 'iq16', sf, bw)
        self.assertEqual(len(regions), 1)
        start = regions[0][0]
        self.assertLessEqual(4 * count, start)
        self.assertLessEqual(start, 8 * count)


if __name__ == '__main__':
    unittest.main()
