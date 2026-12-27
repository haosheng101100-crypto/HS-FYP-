import importlib.util
import json
from pathlib import Path
import tempfile
import time
import threading
import unittest
from unittest.mock import patch

SOURCE=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/sim/src/imu_boundary_probe.py')


class BoundaryProbeTest(unittest.TestCase):
    def probe(self,path):
        self.assertTrue(SOURCE.exists(),'bounded boundary diagnostics not implemented')
        spec=importlib.util.spec_from_file_location('imu_boundary_probe',SOURCE)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        return module.Probe(path,threshold_ms=.01,max_events=3)

    def test_summary_is_independent_of_subsequent_stage_updates(self):
        with tempfile.TemporaryDirectory() as temp:
            probe=self.probe(Path(temp)/'probe.json')
            snapshot=probe.summary()
            probe.wrap('later',lambda:None)()
            self.assertNotIn('later',snapshot['stages'])
            probe.close()

    def test_close_freezes_late_worker_updates_without_holding_lock_during_serialization(self):
        with tempfile.TemporaryDirectory() as temp:
            probe=self.probe(Path(temp)/'probe.json')
            entered=threading.Event();release=threading.Event()
            def slow():entered.set();release.wait(2)
            worker=threading.Thread(target=probe.wrap('late_stage',slow))
            original=json.dumps
            def serialize(snapshot,*a,**k):
                release.set();worker.join(1)
                self.assertFalse(worker.is_alive(),'snapshot lock must not cover serialization')
                self.assertNotIn('late_stage',snapshot['stages'])
                return original(snapshot,*a,**k)
            try:
                worker.start();self.assertTrue(entered.wait(1))
                with patch.object(json,'dumps',serialize):probe.close()
            finally:release.set();worker.join(2)

    def test_common_enqueue_records_udp_and_ros_inputs_once_without_changing_payload(self):
        with tempfile.TemporaryDirectory() as temp:
            probe=self.probe(Path(temp)/'probe.json')
            received=[]
            entry=probe.wrap('input.enqueue',lambda item:received.append(item),source='input')
            udp=b'TAP 0 1234 0 0';ros=('ros',4567,[],[],[],[],[])
            entry(udp);entry(ros)
            self.assertEqual(received,[udp,ros])
            self.assertEqual(probe.summary()['input']['count'],2)
            self.assertEqual(probe.last_input['source_us'],4567)
            probe.close()

    def test_wrapper_preserves_results_errors_and_bounded_records(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'probe.json';probe=self.probe(path)
            token=object()
            def original(value):time.sleep(.001);return value
            wrapped=probe.wrap('publisher',original)
            for _ in range(20):self.assertIs(wrapped(token),token)
            def broken():raise ValueError('original failure')
            with self.assertRaisesRegex(ValueError,'original failure'):
                probe.wrap('broken',broken)()
            self.assertFalse(path.exists(),'no hot-path file writes')
            probe.close();probe.close()
            data=json.loads(path.read_text())
            self.assertEqual(data['stages']['publisher']['calls'],20)
            self.assertLessEqual(len(data['stages']['publisher']['largest']),3)
            self.assertEqual(data['stages']['broken']['calls'],1)
            self.assertGreater(data['stages']['publisher']['max_wall_ms'],.01)

    def test_input_observations_keep_real_source_and_storage_failure_is_nonfatal(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'directory';path.mkdir();probe=self.probe(path)
            probe.input(b'TAP 0 1234 0 0')
            time.sleep(.001)
            probe.input(('ros',4567,[],[],[],[],[]))
            probe.close()
            gap=probe.summary()['input']['largest'][0]
            self.assertEqual(gap['before_source_us'],1234)
            self.assertEqual(gap['after_source_us'],4567)


if __name__=='__main__':unittest.main()
