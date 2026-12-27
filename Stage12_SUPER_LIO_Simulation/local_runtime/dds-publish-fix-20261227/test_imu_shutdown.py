"""Exercise actual sensor cleanup with failing optional storage and IMU publication."""
import contextlib
import io
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch
from types import SimpleNamespace

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'));sys.path.insert(0,str(ROOT/'bridge_nodes'))
import lidar_imu as sim


class ImuShutdownTest(unittest.TestCase):
    def run_sensor(self,producer_fails):
        cleanup=[];stop={'flag':False}
        class Output:
            def __init__(self,*a,truth_cb=None,**k):
                self.pub_cloud=SimpleNamespace(publish=lambda *a:None)
                self.pub_imu=SimpleNamespace(publish=lambda *a:None)
                for i in range(1,181):
                    truth_cb(i*1667,[0,0,0],[0,0,0],[1,0,0,0],[0,0,0],[0,0,-9.8])
            def imu(self,stamp,*a):
                if producer_fails:raise ValueError('primary producer failure')
                if stamp==180*1667:stop['flag']=True
            def cloud(self,*a,**k):pass
            def shutdown(self):
                cleanup.append(not any(t.name=='sim-imu-publisher' and t.is_alive()
                                       for t in threading.enumerate()))
        with tempfile.TemporaryDirectory() as temp:
            csv_path=Path(temp)/'scans.csv';csv_path.mkdir()
            Path(str(csv_path)+'.imu-delivery.json').mkdir()
            command=['lidar_imu.py','--world',str(ROOT/'sim/worlds/forest_rect14x10_dense.yaml'),
                     '--pattern',str(ROOT/'sim/pattern/mid360_pattern.csv'),'--new-lidar',
                     '--truth-topic','/fixture/state','--no-noise','--duration','.1',
                     '--scan-csv',str(csv_path)]
            output=io.StringIO();error=None;code=None
            with patch.object(sim,'RosOut',Output),patch.object(sim,'install_stop_handler',lambda:stop),\
                 patch.object(sys,'argv',command),\
                 patch.dict(os.environ,{'STAGE12_IMU_WORKER':'1','STAGE12_SCAN_DIAGNOSTICS':'0',
                                        'STAGE12_RAYCAST_CPU_PULSE_MS':'0'}),contextlib.redirect_stdout(output):
                try:code=sim.main()
                except Exception as exc:error=exc
        return error,code,cleanup,output.getvalue()

    def test_optional_boundary_close_error_does_not_mask_primary_worker_error(self):
        class BrokenProbe:
            def __init__(self,*a,**k):pass
            def wrap(self,name,function,**k):return function
            def close(self):raise RuntimeError('optional boundary failure')
        with patch.dict(os.environ,{'STAGE12_IMU_BOUNDARY_DIAGNOSTICS':'1'}),\
             patch('imu_boundary_probe.Probe',BrokenProbe):
            error,_,cleanup,output=self.run_sensor(True)
        self.assertIsInstance(error,RuntimeError)
        self.assertIsInstance(error.__cause__,ValueError)
        self.assertEqual(str(error.__cause__),'primary producer failure')
        self.assertEqual(cleanup,[True])
        self.assertIn('optional boundary failure',output)

    def test_optional_diagnostic_failure_preserves_primary_error_and_ros_cleanup(self):
        error,_,cleanup,output=self.run_sensor(True)
        self.assertIsInstance(error,RuntimeError)
        self.assertIsInstance(error.__cause__,ValueError)
        self.assertEqual(str(error.__cause__),'primary producer failure')
        self.assertEqual(cleanup,[True],'ROS must close after the IMU worker has stopped')
        self.assertIn('WARNING',output)

    def test_optional_diagnostic_failure_does_not_abort_normal_cleanup(self):
        error,code,cleanup,output=self.run_sensor(False)
        self.assertIsNone(error)
        self.assertIn(code,(0,1))
        self.assertEqual(cleanup,[True])
        self.assertIn('WARNING',output)


if __name__=='__main__':unittest.main()
