"""Offline reconstruction of six recorded scans; no ROS or flight is started."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0, str(ROOT / 'sim/src'))
sys.path.insert(0, str(ROOT / 'bridge_nodes'))
import lidar_imu as sim

run = ROOT / '.runs/missionA-final18-20261224-140738-f-forest_rect14x10_dense-2ms-r2-01-01'
rows = list(csv.DictReader((run / 'scans.csv').open()))
targets = {54500000, 54700000, 54800000, 55000000, 55200000, 55500000}
tap = list(csv.DictReader((run / 'tap.csv').open()))
rays, times, _ = sim.raycast.load_pattern_all(str(ROOT / 'sim/pattern/mid360_pattern.csv'))
window_rows = round(.1 / np.median(np.diff(times)))
world = sim.raycast.World.load(str(run / 'world_used.yaml'))
scan_index = 0
results = []
for row in rows:
    if row['reason'] not in ('ok', 'empty'):
        continue
    stamp = int(row['t_start_us'])
    if stamp in targets:
        selected = [r for r in tap if stamp - 10000 <= int(r['t_us']) <= stamp + 110000]
        buf = sim.TruthBuffer()
        for r in selected:
            vals = lambda names: [float(r[n]) for n in names.split()]
            p, v, q = sim.frames.wire_to_world(vals('pn pe pd'), vals('vn ve vd'), vals('qw qx qy qz'))
            buf.add(int(r['t_us']), p, v, q, vals('wx wy wz'), vals('ax ay az'))
        indices = sim.raycast.window_indices(20000, scan_index * window_rows, window_rows, len(rays))
        sensor = sim.Sensor(world, rays[indices], times[indices] - times[indices][0])
        assert buf.window_clean(stamp, stamp + int(round(sensor.times[-1] * 1e6)))
        samples = []
        for _ in range(3):
            sensor.scan(buf, stamp)
            samples.append(dict(wall_ms=sensor.last_cast_ms, thread_cpu_ms=sensor.last_cast_cpu_ms))
        result = dict(t_start_us=stamp, pattern_window_index=scan_index,
                      recorded_wall_ms=float(row['cast_ms']), recorded_thread_cpu_ms=float(row['cast_cpu_ms']),
                      offline_reconstruction_ms=samples)
        results.append(result)
        print(json.dumps(result), flush=True)
    scan_index += 1
target = HERE / 'outputs/雷达异常帧离线计算复验.json'
target.write_text(json.dumps(dict(no_flight=True, trials_per_scan=3, scans=results), ensure_ascii=False, indent=2) + '\n')
