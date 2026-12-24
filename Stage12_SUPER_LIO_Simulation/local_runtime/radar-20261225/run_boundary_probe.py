"""One visible, unchanged-config sortie with bounded resource observations."""
import collections
import csv
import datetime
import json
import os
from pathlib import Path
import subprocess
import time

HERE = Path(__file__).resolve().parents[1]
WORK = Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT = WORK / 'stage12-data/super_super_apm'
tag = os.environ.get('STAGE12_DIAG_TAG', 'boundaryprobe-' + datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
run = ROOT / '.runs' / ('missionA-' + tag + '-01-01')
environment = dict(os.environ, STAGE12_TAG=tag, STAGE12_WORLD=os.environ.get('STAGE12_WORLD','forest_rect14x10_dense.yaml'),
                   STAGE12_SPEED=os.environ.get('STAGE12_SPEED','2'), STAGE12_AUTOCLOSE='1')
log_path = HERE / 'work' / (tag + '.log')
thermal_paths = list(Path('/sys/class/thermal').glob('thermal_zone*/temp'))
throttle_paths = list(Path('/sys/devices/system/cpu/cpu4/thermal_throttle').glob('*_throttle_count'))


def number(path):
    try:
        return int(path.read_text().strip())
    except (OSError, ValueError):
        return None


def resources():
    item = dict(monotonic_s=time.monotonic())
    item['sensor_cpu_reported_khz'] = number(Path('/sys/devices/system/cpu/cpu4/cpufreq/scaling_cur_freq'))
    item['thermal_millicelsius'] = {str(p): number(p) for p in thermal_paths}
    item['throttle_count'] = {str(p): number(p) for p in throttle_paths}
    mem = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, value = line.split(':', 1)
        if key in ('MemAvailable', 'SwapFree'):
            mem[key + '_kb'] = int(value.split()[0])
    item.update(mem)
    item['memory_pressure'] = Path('/proc/pressure/memory').read_text().strip()
    return item


start = time.monotonic()
ring = collections.deque(maxlen=40)
kept = []
triggers = []
minimum_khz = maximum_khz = minimum_mem = None
max_temperature = None
seen_scan_count = 0
scans = []
initial = resources()
deadline = start + 480
with log_path.open('w') as logfile:
    child = subprocess.Popen(['bash', str(WORK / 'run_stage12_current.sh'), 'fly'],
                             env=environment, stdout=logfile, stderr=subprocess.STDOUT)
    # The launcher already inherited the full allowed CPU set before this monitor is pinned.
    os.sched_setaffinity(0, {17})
    try:
        while child.poll() is None:
            if time.monotonic() > deadline:
                child.terminate()
                raise TimeoutError('diagnostic launcher exceeded 480 seconds')
            sample = resources()
            ring.append(sample)
            freq = sample['sensor_cpu_reported_khz']
            if freq is not None:
                minimum_khz = freq if minimum_khz is None else min(minimum_khz, freq)
                maximum_khz = freq if maximum_khz is None else max(maximum_khz, freq)
            minimum_mem = sample['MemAvailable_kb'] if minimum_mem is None else min(minimum_mem, sample['MemAvailable_kb'])
            temperatures = [t for t in sample['thermal_millicelsius'].values() if t is not None]
            if temperatures:
                temp = max(temperatures)
                max_temperature = temp if max_temperature is None else max(max_temperature, temp)
            path = run / 'scans.csv'
            if path.exists():
                scans = list(csv.DictReader(path.open()))
                for scan in scans[seen_scan_count:]:
                    if scan.get('cast_ms') and float(scan['cast_ms']) > 100 and len(triggers) < 3:
                        triggers.append(dict(observed_monotonic_s=sample['monotonic_s'], scan=scan))
                        kept.extend(list(ring))
                seen_scan_count = len(scans)
            if triggers and sample['monotonic_s'] - triggers[-1]['observed_monotonic_s'] < 4:
                kept.append(sample)
            time.sleep(.1)
        code = child.wait()
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=30)

events = [json.loads(line) for line in (WORK / 'stage12_events' / (tag + '.jsonl')).read_text().splitlines()]
valid = [s for s in scans if s.get('reason') == 'ok']
output = dict(tag=tag, run_path=str(run), launcher_exit_code=code,
              monitoring_interval_s=.1, monitoring_cpu=17,
              no_algorithm_or_parameter_change=True, lifecycle=events,
              elapsed_s=time.monotonic()-start, scan_max_ms=max(float(s['cast_ms']) for s in valid) if valid else None,
              sensor_cpu_reported_min_khz=minimum_khz, sensor_cpu_reported_max_khz=maximum_khz,
              max_temperature_millicelsius=max_temperature, min_memory_available_kb=minimum_mem,
              initial_resources=initial, final_resources=resources(), triggers=triggers,
              bounded_trigger_context=kept[:500], console_log=str(log_path))
target = Path(os.environ.get('STAGE12_DIAG_OUTPUT', str(HERE / 'outputs' / (tag + '.json'))))
target.write_text(json.dumps(output, ensure_ascii=False, indent=2) + '\n')
score = run / 'score.json'
if score.exists():
    print(score.read_text())
print(json.dumps({k:v for k,v in output.items() if k not in ('lifecycle','bounded_trigger_context','initial_resources','final_resources')}, ensure_ascii=False), flush=True)
