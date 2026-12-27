"""Opt-in, bounded measurements around unchanged simulated LiDAR calculations."""
import atexit
from collections import deque
import functools
import gc
import json
import os
from pathlib import Path
import resource
import threading
import time


def _number(path):
    try:
        return int(Path(path).read_text().strip())
    except (OSError, ValueError):
        return None


def _state():
    base = '/sys/devices/system/cpu/cpu4'
    return dict(
        reported_khz=_number(base + '/cpufreq/scaling_cur_freq'),
        core_throttle_count=_number(base + '/thermal_throttle/core_throttle_count'),
        package_throttle_count=_number(base + '/thermal_throttle/package_throttle_count'),
        max_rss_kb=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
    )


def _usage():
    r = resource.getrusage(resource.RUSAGE_THREAD)
    return dict(minor_faults=r.ru_minflt, major_faults=r.ru_majflt,
                voluntary_switches=r.ru_nvcsw, involuntary_switches=r.ru_nivcsw)


class Probe:
    def __init__(self, caster, sensor, path, threshold_ms, max_events):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open('w', buffering=1)
        self.threshold_ms = threshold_ms
        self.max_events = max_events
        self.frames = self.slow = self.saved = 0
        self.maximum_ms = 0.0
        self.previous = deque(maxlen=3)
        self.stage_totals = {}
        self.restores = []
        self.frame = None
        self.thread_ident = threading.get_ident()
        self.gc_begin = None
        self.closed = False
        self._write(dict(kind='metadata', pid=os.getpid(), tid=threading.get_native_id(),
                         affinity=sorted(os.sched_getaffinity(0)), threshold_ms=threshold_ms,
                         max_events=max_events, state=_state(),
                         thread_environment={k:os.environ.get(k) for k in
                             ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS')}))
        for name in ('cast', '_cast_trunks_flat', '_cast_obbs_banded', '_cast_obbs_flat'):
            if hasattr(caster, name):
                self._wrap(caster, name)
        original = sensor.scan
        self.restores.append((sensor, 'scan', original))

        @functools.wraps(original)
        def scan(buf, stamp):
            before = _state()
            usage = _usage()
            frame = dict(t_start_us=int(stamp), stages=[], gc=[])
            self.frame = frame
            wall = time.perf_counter_ns()
            cpu = time.thread_time_ns()
            try:
                return original(buf, stamp)
            finally:
                frame['wall_ms'] = (time.perf_counter_ns() - wall) / 1e6
                frame['thread_cpu_ms'] = (time.thread_time_ns() - cpu) / 1e6
                self.frame = None
                frame['usage_delta'] = {k:v - usage[k] for k,v in _usage().items()}
                self.frames += 1
                self.maximum_ms = max(self.maximum_ms, frame['wall_ms'])
                if frame['wall_ms'] > self.threshold_ms:
                    self.slow += 1
                    if self.saved < self.max_events:
                        self.saved += 1
                        self._write(dict(kind='slow_scan', before=before, after=_state(),
                                         previous=list(self.previous), frame=frame))
                self.previous.append(frame)
        sensor.scan = scan
        gc.callbacks.append(self._gc)
        atexit.register(self.close)

    def _write(self, record):
        if self.file is not None:
            try:
                self.file.write(json.dumps(record, ensure_ascii=False) + '\n')
            except OSError:
                # Diagnostic I/O must not stop the sensor or alter its numerical result.
                try:
                    self.file.close()
                except OSError:
                    pass
                self.file = None

    def _gc(self, phase, info):
        if threading.get_ident() != self.thread_ident or self.frame is None:
            return
        if phase == 'start':
            self.gc_begin = time.perf_counter_ns()
        elif self.gc_begin is not None:
            if len(self.frame['gc']) < 8:
                self.frame['gc'].append(dict(generation=info.get('generation'),
                    wall_ms=(time.perf_counter_ns()-self.gc_begin)/1e6,
                    collected=info.get('collected')))
            self.gc_begin = None

    def _wrap(self, owner, name):
        original = getattr(owner, name)
        self.restores.append((owner, name, original))

        @functools.wraps(original)
        def measured(*args, **kwargs):
            wall = time.perf_counter_ns()
            cpu = time.thread_time_ns()
            try:
                return original(*args, **kwargs)
            finally:
                elapsed = (time.perf_counter_ns()-wall)/1e6
                elapsed_cpu = (time.thread_time_ns()-cpu)/1e6
                summary = self.stage_totals.setdefault(name, dict(calls=0, wall_ms=0.0, thread_cpu_ms=0.0, max_wall_ms=0.0))
                summary['calls'] += 1
                summary['wall_ms'] += elapsed
                summary['thread_cpu_ms'] += elapsed_cpu
                summary['max_wall_ms'] = max(summary['max_wall_ms'], elapsed)
                if self.frame is not None and len(self.frame['stages']) < 64:
                    self.frame['stages'].append(dict(name=name, wall_ms=elapsed,
                        thread_cpu_ms=elapsed_cpu, shapes=[list(getattr(a,'shape',())) for a in args[:4]]))
        setattr(owner, name, measured)

    def close(self):
        if self.closed:
            return
        self.closed = True
        if self._gc in gc.callbacks:
            gc.callbacks.remove(self._gc)
        for owner, name, original in reversed(self.restores):
            setattr(owner, name, original)
        self._write(dict(kind='summary', frames=self.frames, over_threshold_frames=self.slow,
                         saved_events=self.saved, max_sensor_scan_ms=self.maximum_ms,
                         stages=self.stage_totals, final_state=_state()))
        if self.file is not None:
            self.file.close()
        atexit.unregister(self.close)


def attach(caster, sensor, path, threshold_ms=100.0, max_events=4):
    return Probe(caster, sensor, path, threshold_ms, max_events)
