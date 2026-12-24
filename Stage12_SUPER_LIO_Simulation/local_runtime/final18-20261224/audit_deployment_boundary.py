"""Read existing runs only; retain compact deployment-boundary measurements."""
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
WORK = Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT = WORK / 'stage12-data/super_super_apm'
sys.path.insert(0, str(ROOT / 'scripts'))
from plot_sitl import columns


def sha(path):
    return hashlib.file_digest(Path(path).open('rb'), 'sha256').hexdigest()


cal = json.loads((ROOT / 'calib/calib.json').read_text())
rotation, translation = np.array(cal['R_WL']), np.array(cal['t_WL'])
results = []
for row in csv.DictReader((HERE / 'outputs/最终批次全部尝试.csv').open()):
    run = Path(row['run_path'])
    manifest = json.loads((run / 'manifest.json').read_text())
    checks = {}
    for key, pathkey, hashkey in (
        ('planner', 'fsm_node', 'fsm_node_sha256'),
        ('lio', 'node', 'sha256'),
        ('world', 'path', 'sha256'),
        ('calib', 'path', 'sha256'),
    ):
        item = manifest[key]
        checks[key] = sha(item[pathkey]) == item[hashkey]
    checks['config'] = sha(manifest['planner']['config_src']) == manifest['planner']['config_sha256']
    checks['world_snapshot'] = sha(run / 'world_used.yaml') == manifest['world']['sha256']
    checks['config_snapshot'] = sha(run / 'planner_used.yaml') == manifest['planner']['config_sha256']
    checks['fcu_params'] = all(sha(item['path']) == item['sha256'] for item in manifest['parms'])
    checks['sitl'] = all(sha(item['path']) == item['sha256'] for item in manifest['extra'])
    checks['airframe'] = sha(run / 'airframe_model.json') == sha(ROOT / 'sim/models/quad_1630g_250mm.json')

    a = columns(run / 'traj.csv.cmd.csv', ['t_us', 'x_l', 'y_l', 'z_l', 'vx_l', 'vy_l', 'vz_l', 'ax_l', 'ay_l', 'az_l'])
    w = columns(run / 'wire.csv', ['cmd_source_us', 'p_l_x', 'p_l_y', 'p_l_z', 'v_l_x', 'v_l_y', 'v_l_z', 'a_l_x', 'a_l_y', 'a_l_z', 'p_w_x', 'p_w_y', 'p_w_z', 'cmd_rx_mono_us', 'wire_tx_mono_us'])
    _, unique = np.unique(a[:, 0], return_index=True)
    a = a[unique]
    indices = np.searchsorted(a[:, 0], w[:, 0])
    selected = np.flatnonzero(indices < len(a))
    selected = selected[np.abs(a[indices[selected], 0] - w[selected, 0]) < 1]
    diffs = np.abs(a[indices[selected], 1:10] - w[selected, 1:10])
    conversion = np.linalg.norm(w[:, 10:13] - (w[:, 1:4] @ rotation.T + translation), axis=1)
    delay = (w[:, 14] - w[:, 13]) / 1000
    nav = columns(run / 'nav.csv', ['t_us', 'age_s', 'refused', 'armed'])
    phases = list(csv.DictReader((run / 'phase.csv').open()))
    start = next(float(p['t_sim_us']) for p in phases if p['phase'] == 'takeoff')
    end = next(float(p['t_sim_us']) for p in phases if p['phase'] == 'land')
    flying_nav = nav[(nav[:, 0] >= start) & (nav[:, 0] <= end)]
    scans = list(csv.DictReader((run / 'scans.csv').open()))
    flying_scans = [s for s in scans if start <= float(s['t_start_us']) <= end]
    valid_scans = [s for s in flying_scans if s['reason'] == 'ok']
    worst_scan = max(valid_scans, key=lambda s: float(s['cast_ms']))
    events = [json.loads(line) for line in (WORK / 'stage12_events' / (row['tag'] + '.jsonl')).read_text().splitlines()]
    ready = next(e for e in events if e['event'] == 'rviz_ready')
    flight = next(e for e in events if e['event'] == 'flight_started')
    log = (run / 'traj.log').read_text(errors='replace')
    results.append(dict(
        tag=row['tag'], source_head=manifest['repo']['head'], file_checks=checks,
        source_cmd_samples=len(a), wire_samples=len(w), matched_wire_samples=len(selected),
        matched_pva_max_abs=float(diffs.max()), frame_conversion_max_m=float(conversion.max()),
        bridge_delay_p99_ms=float(np.percentile(delay, 99)), bridge_delay_max_ms=float(delay.max()),
        nav_age_p99_s=float(np.percentile(flying_nav[:, 1], 99)), nav_age_max_s=float(flying_nav[:, 1].max()),
        nav_refused_samples=int(np.count_nonzero(flying_nav[:, 2])),
        flight_scan_rows=len(flying_scans), scan_non_ok=sum(s['reason'] != 'ok' for s in flying_scans),
        worst_scan=worst_scan,
        rviz_ready_before_flight=ready['time_utc'] < flight['time_utc'],
        power_profile=flight['power_profile'], planner_cores=flight['planner_cores'],
        unverified_brake_logs=log.count('COMMITTED-BRAKE: no verified full stop'),
        unknown_block_logs=sum('BODY-CLEARANCE' in line and 'UNKNOWN' in line for line in log.splitlines()),
        constraint_violation_logs=log.count('Constraint violation'),
    ))

tracked = [
    'hku_super/super_planner/src/super_core/super_planner.cpp',
    'hku_super/config/super_planner_sitl_2ms.yaml',
    'hku_super/config/super_planner_sitl_4ms.yaml',
    'sim/src/lidar_imu.py', 'sim/src/raycast.py', 'calib/calib.json',
    'sim/models/quad_1630g_250mm.json',
]
unchanged = {}
for name in tracked:
    original = subprocess.check_output(['git', '-C', str(ROOT), 'show', 'HEAD:' + name])
    unchanged[name] = hashlib.sha256(original).hexdigest() == sha(ROOT / name)
output = dict(tracked_files_equal_fixed_head=unchanged, runs=results)
target = HERE / 'outputs/部署与算法责任边界核验.json'
target.write_text(json.dumps(output, ensure_ascii=False, indent=2) + '\n')
print(json.dumps(dict(
    runs=len(results), tracked_files_equal_fixed_head=unchanged,
    all_recorded_file_hashes_match=all(all(r['file_checks'].values()) for r in results),
    max_matched_pva_difference=max(r['matched_pva_max_abs'] for r in results),
    max_frame_conversion_m=max(r['frame_conversion_max_m'] for r in results),
    all_rviz_ready_before_flight=all(r['rviz_ready_before_flight'] for r in results),
    power_profiles=sorted(set(r['power_profile'] for r in results)),
    planner_cores=sorted(set(r['planner_cores'] for r in results)),
    output=str(target),
), ensure_ascii=False, indent=2))
for r in results:
    print(json.dumps({k:r[k] for k in ('tag','matched_wire_samples','bridge_delay_p99_ms','nav_age_p99_s','nav_refused_samples','scan_non_ok','worst_scan','unverified_brake_logs','unknown_block_logs','constraint_violation_logs')}, ensure_ascii=False))
