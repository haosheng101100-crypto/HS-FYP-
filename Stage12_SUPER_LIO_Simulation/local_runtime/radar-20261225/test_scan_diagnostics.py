import importlib.util
import json
from pathlib import Path
import tempfile
import types
import unittest
import sys

SOURCE = Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/sim/src/scan_diagnostics.py')


class ScanDiagnosticsTest(unittest.TestCase):
    def load(self):
        self.assertTrue(SOURCE.exists(), 'bounded scan diagnostics are not implemented')
        spec = importlib.util.spec_from_file_location('scan_diagnostics', SOURCE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_probe_preserves_result_identity_and_bounds_evidence(self):
        module = self.load()
        result = object()
        caster = types.SimpleNamespace(cast=lambda *a, **k: result)
        class Sensor:
            def scan(self, buf, stamp):
                return caster.cast(buf, stamp)
        sensor = Sensor()
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'diagnostics.jsonl'
            handle = module.attach(caster, sensor, output, threshold_ms=0, max_events=2)
            try:
                for stamp in range(8):
                    self.assertIs(sensor.scan(None, stamp), result)
            finally:
                handle.close()
            records = [json.loads(line) for line in output.read_text().splitlines()]
            self.assertEqual(sum(r['kind'] == 'slow_scan' for r in records), 2)
            summary = records[-1]
            self.assertEqual(summary['kind'], 'summary')
            self.assertEqual(summary['frames'], 8)
            self.assertEqual(summary['over_threshold_frames'], 8)
            self.assertLess(output.stat().st_size, 100000)
            self.assertIs(sensor.scan(None, 9), result)

    def test_probe_propagates_original_exception(self):
        module = self.load()
        class Failure(Exception):
            pass
        def cast(*a, **k):
            raise Failure('original geometry failure')
        caster = types.SimpleNamespace(cast=cast)
        sensor = types.SimpleNamespace(scan=lambda buf, stamp: caster.cast(buf, stamp))
        with tempfile.TemporaryDirectory() as directory:
            handle = module.attach(caster, sensor, Path(directory)/'diagnostics.jsonl')
            try:
                with self.assertRaisesRegex(Failure, 'original geometry failure'):
                    sensor.scan(None, 0)
            finally:
                handle.close()

    def test_real_twenty_thousand_ray_scan_is_bit_identical(self):
        import numpy as np
        root=SOURCE.parents[2]
        sys.path.insert(0,str(root/'bridge_nodes'))
        sys.path.insert(0,str(root/'sim/src'))
        import lidar_imu as sensor_module
        module=self.load()
        rays,times,_=sensor_module.raycast.load_pattern(str(root/'sim/pattern/mid360_pattern.csv'),n=20000)
        world=sensor_module.raycast.World.load(str(root/'sim/worlds/forest_rect14x10_dense.yaml'))
        buf=sensor_module.TruthBuffer()
        for i in range(241):
            t=i/1200
            buf.add(round(t*1e6),[-6.5+.2*t,-4.5,2],[.2,0,0],[1,0,0,0],[0,0,0],[0,0,-9.80665])
        sensor=sensor_module.Sensor(world,rays,times,range_noise=0)
        expected=sensor.scan(buf,0)
        with tempfile.TemporaryDirectory() as directory:
            handle=module.attach(sensor_module.raycast,sensor,Path(directory)/'diagnostics.jsonl',threshold_ms=0)
            try:
                actual=sensor.scan(buf,0)
            finally:
                handle.close()
        self.assertEqual(len(expected),len(actual))
        for left,right in zip(expected,actual):
            self.assertTrue(np.array_equal(left,right),'diagnostics changed sensor geometry')


if __name__ == '__main__':
    unittest.main()
