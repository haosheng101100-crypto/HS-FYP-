"""Replay recorded truth through the real sensor loop, with one honest CPU-cost pulse."""
import contextlib
import csv
import datetime
import io
import json
import os
from pathlib import Path
import socket
import sys
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

HERE=Path(__file__).resolve().parents[1]
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'))
sys.path.insert(0,str(ROOT/'bridge_nodes'))
import lidar_imu as sim


def replay(worker,pulse_count=1):
    path=ROOT/'.runs/missionA-final18-20261224-140738-f-forest_rect14x10_dense-2ms-r2-01-01/tap.csv'
    with path.open() as handle:
        rows=[r for r in csv.DictReader(handle) if 53000000<=int(r['t_us'])<=55500000][::2]
    port=19487
    received=[]
    fault=[]
    class Output:
        def __init__(self,*a,**k):pass
        def imu(self,stamp,gyro,accel):received.append((time.monotonic(),stamp,gyro.copy(),accel.copy()))
        def cloud(self,*a,**k):pass
        def shutdown(self):pass
    def feeder():
        deadline=time.monotonic()+15
        token=f'{port:04X}'
        while time.monotonic()<deadline:
            if any(line.split()[1].endswith(':'+token) for line in Path('/proc/net/udp').read_text().splitlines()[1:]):break
            time.sleep(.01)
        else:return
        time.sleep(.05)
        base=time.monotonic();first=int(rows[0]['t_us'])
        fields='t_us pn pe pd vn ve vd qw qx qy qz wx wy wz ax ay az'.split()
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
            for row in rows:
                delay=base+(int(row['t_us'])-first)/1e6-time.monotonic()
                if delay>0:time.sleep(delay)
                sock.sendto(('TAP 0 '+' '.join(row[k] for k in fields)).encode(),('127.0.0.1',port))
    original=sim.raycast.cast
    count=0
    def cast(*a,**k):
        nonlocal count
        count+=1
        result=original(*a,**k)
        if 8<=count<8+pulse_count:
            start=time.thread_time();wall=time.monotonic();extra=0
            while time.thread_time()-start<.210:
                result=original(*a,**k);extra+=1
            fault.append(dict(extra_geometry_calls=extra,wall_ms=(time.monotonic()-wall)*1000,thread_cpu_ms=(time.thread_time()-start)*1000))
        return result
    command=['lidar_imu.py','--world',str(ROOT/'sim/worlds/forest_rect14x10_dense.yaml'),
             '--pattern',str(ROOT/'sim/pattern/mid360_pattern.csv'),'--new-lidar','--points','20000',
             '--port',str(port),'--duration','2.0','--no-noise']
    source=threading.Thread(target=feeder,daemon=True)
    with patch.object(sim,'RosOut',Output),patch.object(sim.raycast,'cast',cast),patch.object(sys,'argv',command),\
         patch.dict(os.environ,{'STAGE12_IMU_WORKER':str(worker),'STAGE12_SCAN_DIAGNOSTICS':'0'}),contextlib.redirect_stdout(io.StringIO()):
        source.start()
        exit_code=sim.main()
        source.join(timeout=5)
    times=np.array([r[0] for r in received]);stamps=np.array([r[1] for r in received])
    gaps=np.diff(times)*1000
    summary=dict(imu_worker=worker,real_sensor_loop=True,flight=False,pulse_count=pulse_count,
        injected_fault=fault,exit_code=exit_code,published=len(received),
        max_publish_gap_ms=float(gaps.max()),p99_publish_gap_ms=float(np.percentile(gaps,99)),
        monotonic_source_stamps=bool(np.all(np.diff(stamps)>0)),
        source_stamp_spacing_p50_us=float(np.median(np.diff(stamps))),
        gaps_over_50ms=int(np.count_nonzero(gaps>50)))
    return summary


class ImuIsolationTest(unittest.TestCase):
    def test_five_cpu_slow_scans_do_not_block_imu_delivery(self):
        result=replay(1,pulse_count=5)
        (HERE/'outputs/IMU连续慢帧隔离复现20261225.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False),flush=True)
        self.assertEqual(len(result['injected_fault']),5)
        self.assertTrue(all(f['thread_cpu_ms']>200 for f in result['injected_fault']))
        self.assertGreater(result['published'],300)
        self.assertTrue(result['monotonic_source_stamps'])
        self.assertLess(result['max_publish_gap_ms'],50)

    def test_cpu_slow_scan_does_not_block_imu_delivery(self):
        result=replay(1)
        suffix='after' if result['max_publish_gap_ms']<50 else 'before'
        target=HERE/'outputs'/f'IMU慢帧隔离复现20261225-{suffix}.json'
        if target.exists():target=target.with_name(target.stem+'-'+datetime.datetime.now().strftime('%H%M%S')+'.json')
        target.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False),flush=True)
        self.assertTrue(result['injected_fault'])
        self.assertGreater(result['injected_fault'][0]['thread_cpu_ms'],200)
        self.assertGreater(result['published'],300)
        self.assertTrue(result['monotonic_source_stamps'])
        self.assertLess(result['max_publish_gap_ms'],50,'slow raycast must not stall the independent IMU publisher')


if __name__=='__main__':unittest.main()
