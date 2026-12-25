import importlib.util
from pathlib import Path
import sys
import threading
import time
import unittest
import numpy as np

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'));sys.path.insert(0,str(ROOT/'bridge_nodes'))
import lidar_imu as sim


class IndependentImuTest(unittest.TestCase):
    def module(self):
        source=ROOT/'sim/src/imu_delivery.py'
        self.assertTrue(source.exists(),'independent IMU stream not implemented')
        spec=importlib.util.spec_from_file_location('imu_delivery',source)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        return module

    def test_concurrent_close_does_not_leave_accepted_sample_after_sentinel(self):
        module=self.module();entered=threading.Event();release=threading.Event()
        processed=[];accepted=[]
        def decode(item):processed.append(item)
        worker=module.IndependentImu(None,decode,lambda *a:None,200,sim.imu_decimation)
        original_put=worker.queue.put_nowait
        def delayed_put(item):
            entered.set()
            if not release.wait(2):raise RuntimeError('test admission was not released')
            original_put(item)
        worker.queue.put_nowait=delayed_put
        producer=threading.Thread(target=lambda:accepted.append(worker.submit('last sample')))
        closer=threading.Thread(target=worker.close)
        try:
            producer.start();self.assertTrue(entered.wait(1));closer.start()
            # The unprotected close can insert its sentinel while admission is paused.
            time.sleep(.05);release.set()
            producer.join(2);closer.join(5)
            self.assertFalse(producer.is_alive());self.assertFalse(closer.is_alive())
            worker.check()
            self.assertEqual(accepted,[True])
            self.assertEqual(processed,['last sample'])
            self.assertFalse(worker.thread.is_alive())
            self.assertTrue(worker.queue.empty())
        finally:
            release.set();producer.join(2)
            if closer.ident is not None:closer.join(5)
            worker.close()

    def test_worker_errors_are_reported_to_owner(self):
        module=self.module()
        class Broken:
            def imu_sample(self,*args):raise ValueError('real producer error')
        worker=module.IndependentImu(Broken(),lambda x:x,lambda *a:None,200,sim.imu_decimation)
        for i in range(60):worker.submit((i*1667,np.zeros(3),np.zeros(3),np.array([1,0,0,0]),np.zeros(3),np.zeros(3)))
        worker.close()
        with self.assertRaises(RuntimeError):worker.check()
        self.assertIsInstance(worker.error,ValueError)
        self.assertFalse(worker.thread.is_alive())

    def test_queue_overload_is_bounded_and_reported(self):
        module=self.module();entered=threading.Event();release=threading.Event()
        def decode(x):entered.set();release.wait(2);return None
        worker=module.IndependentImu(None,decode,lambda *a:None,200,sim.imu_decimation,max_queue=2)
        self.assertTrue(worker.submit('first'));self.assertTrue(entered.wait(1))
        self.assertTrue(worker.submit('second'));self.assertTrue(worker.submit('third'))
        self.assertFalse(worker.submit('overflow'))
        with self.assertRaises(RuntimeError):worker.check()
        release.set();worker.close()
        self.assertFalse(worker.thread.is_alive())

    def test_recorded_order_and_housing_values_match_serial_sensor(self):
        module=self.module()
        def sensor():
            return sim.Sensor(None,np.zeros((1,2)),np.zeros(1),range_noise=0,
                              gyro_noise_density=0,accel_noise_density=0)
        actual=[]
        separate=sensor()
        worker=module.IndependentImu(separate,lambda x:x,
            lambda t,w,a:actual.append((t,w.copy(),a.copy())),200,sim.imu_decimation)
        reference=sensor();buf=sim.TruthBuffer();expected=[]
        for i in range(1,181):
            t=round(i*1e6/600)
            gyro=np.array([.01*i,.02*np.sin(i),.003])
            accel=np.array([.1,.2,-9.8+.001*i])
            sample=(t,np.zeros(3),np.zeros(3),np.array([1.,0,0,0]),gyro,accel)
            self.assertTrue(worker.submit(sample))
            p,v,q=sim.frames.wire_to_world(sample[1],sample[2],sample[3])
            buf.add(t,p,v,q,gyro,accel)
            if i>=40 and i%3==0:expected.append(reference.imu_sample(buf,len(buf.t)-1))
        worker.close();worker.check()
        self.assertEqual([x[0] for x in actual],[x[0] for x in expected])
        for a,b in zip(actual,expected):
            self.assertTrue(np.array_equal(a[1],b[1]))
            self.assertTrue(np.array_equal(a[2],b[2]))
        self.assertFalse(worker.thread.is_alive())
        self.assertEqual(worker.published,len(expected))


if __name__=='__main__':unittest.main()
