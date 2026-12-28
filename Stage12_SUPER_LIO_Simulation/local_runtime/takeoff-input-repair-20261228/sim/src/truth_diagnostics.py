"""Opt-in, bounded TAP/fanout diagnostics; no sample-path file writes or ROS imports."""
import copy
import functools
import os
from pathlib import Path
import threading
import time

from imu_boundary_probe import Probe

_PROC_MAPS_PATH = Path('/proc/self/maps')
_MAX_MAPS_BYTES = 1024 * 1024
_MAX_SHM_MAPPINGS = 16
_ENVIRONMENT_KEYS = (
    'RMW_IMPLEMENTATION', 'RMW_FASTRTPS_PUBLICATION_MODE', 'RMW_FASTRTPS_USE_QOS_FROM_XML',
    'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
    'ROS_LOCALHOST_ONLY', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS', 'ROS_DOMAIN_ID',
)


def _inspect_maps():
    result = dict(fastrtps_shm_mappings=[], maps_truncated=False, maps_error=None)
    try:
        with _PROC_MAPS_PATH.open('rb') as stream:
            captured = stream.read(_MAX_MAPS_BYTES + 1)
    except OSError as exc:
        result['maps_error'] = f'{type(exc).__name__}: {exc}'
        return result
    result['maps_truncated'] = len(captured) > _MAX_MAPS_BYTES
    captured = captured[:_MAX_MAPS_BYTES]
    if result['maps_truncated'] and not captured.endswith(b'\n'):
        captured = captured.rpartition(b'\n')[0]
    mappings = result['fastrtps_shm_mappings']
    for line in captured.decode('utf-8', errors='replace').splitlines():
        fields = line.split(None, 5)
        if len(fields) < 6 or not fields[5].startswith('/dev/shm/fastrtps_'):
            continue
        if fields[5] not in mappings:
            if len(mappings) >= _MAX_SHM_MAPPINGS:
                result['maps_truncated'] = True
                break
            mappings.append(fields[5])
    return result


class TruthProbe(Probe):
    def __init__(self, path):
        super().__init__(path)
        # The sensor's opt-in settings say nothing about this process's DDS configuration.
        for key in ('sensor_publication_mode', 'rmw_publication_mode', 'rmw_qos_from_xml'):
            self.metadata.pop(key, None)
        self.metadata.update(role='truth_rx',
            effective_environment={key: os.environ.get(key) for key in _ENVIRONMENT_KEYS},
            proc_maps=_inspect_maps())
        self.fanout = dict(count=0, max_gap_ms=0.0, largest=[], last=None,
                           attempts=0, failures=0, errors=[])
        self._work_anchor=None

    def input(self, data):
        try:
            stamp=int(data.split(None,3)[2])
        except (AttributeError,TypeError,ValueError,IndexError):return
        now=time.monotonic_ns();cpu=time.thread_time_ns();tid=threading.get_native_id()
        with self.lock:
            if self.closed:return
            old=self.last_input;self.inputs['count']+=1
            if old is not None:
                gap=(now-old['monotonic_ns'])/1e6
                self.inputs['max_gap_ms']=max(self.inputs['max_gap_ms'],gap)
                if len(self.inputs['largest'])<self.max_events or gap>self.inputs['largest'][-1]['gap_ms']:
                    self._keep(self.inputs['largest'],dict(gap_ms=gap,before_source_us=old['source_us'],
                        after_source_us=stamp,start_ns=old['monotonic_ns'],end_ns=now,tid=tid,
                        thread_cpu_ms=(cpu-old['thread_cpu_ns'])/1e6 if tid==old['tid'] else None),key='gap_ms')
            self.last_input=dict(monotonic_ns=now,source_us=stamp,thread_cpu_ns=cpu,tid=tid)
            self._work_anchor=self.last_input

    def before_receive(self):
        """Receive-return to next receive-start includes every local loop operation."""
        now=time.monotonic_ns();cpu=time.thread_time_ns();tid=threading.get_native_id()
        with self.lock:
            old=self._work_anchor;self._work_anchor=None
            if self.closed or old is None:return
            elapsed=(now-old['monotonic_ns'])/1e6
            state=self.stages.setdefault('truth.loop_work',dict(calls=0,max_wall_ms=0.,over_threshold=0,largest=[]))
            state['calls']+=1;state['max_wall_ms']=max(state['max_wall_ms'],elapsed)
            if elapsed>self.threshold_ms:state['over_threshold']+=1
            if len(state['largest'])<self.max_events or elapsed>state['largest'][-1]['wall_ms']:
                self._keep(state['largest'],dict(start_ns=old['monotonic_ns'],end_ns=now,wall_ms=elapsed,
                    thread_cpu_ms=(cpu-old['thread_cpu_ns'])/1e6 if tid==old['tid'] else None,
                    tid=tid,source_us=old['source_us']))

    def send_attempt(self):
        with self.lock:
            if not self.closed:self.fanout['attempts']+=1

    def send_error(self,data,start,exc):
        try:stamp=int(data.split(None,3)[2])
        except (AttributeError,TypeError,ValueError,IndexError):stamp=None
        with self.lock:
            if self.closed:return
            self.fanout['failures']+=1
            # First bounded failures retain errno/source without sample-path disk I/O.
            if len(self.fanout['errors'])<self.max_events:
                self.fanout['errors'].append(dict(source_us=stamp,start_ns=start,end_ns=time.monotonic_ns(),
                    errno=getattr(exc,'errno',None),error=type(exc).__name__))

    def fanout_completed(self, data):
        try:
            stamp = int(data.split(None, 3)[2])
        except (AttributeError, TypeError, ValueError, IndexError):
            return
        now = time.monotonic_ns()
        cpu = time.thread_time_ns()
        tid = threading.get_native_id()
        with self.lock:
            if self.closed:
                return
            old = self.fanout['last']
            self.fanout['count'] += 1
            if old is not None:
                gap = (now - old['monotonic_ns']) / 1e6
                self.fanout['max_gap_ms'] = max(self.fanout['max_gap_ms'], gap)
                if len(self.fanout['largest']) < self.max_events or gap > self.fanout['largest'][-1]['gap_ms']:
                    self._keep(self.fanout['largest'], dict(gap_ms=gap,
                        before_source_us=old['source_us'], after_source_us=stamp,
                        start_ns=old['monotonic_ns'], end_ns=now, tid=tid,
                        thread_cpu_ms=(cpu-old['thread_cpu_ns'])/1e6 if tid == old['tid'] else None),
                        key='gap_ms')
            self.fanout['last'] = dict(source_us=stamp, monotonic_ns=now, thread_cpu_ns=cpu, tid=tid)

    def summary(self):
        with self.lock:
            snapshot = super().summary()
            snapshot['fanout'] = copy.deepcopy(self.fanout)
            return snapshot


def attach(path, operations, sink=None, metadata=None):
    """Return (wrapped operation dict, probe); optionally wrap a live truth RosSink.

    Operation keys are recv, parse, stats_add, csv_write and fan_send; each is
    optional. recv returns (raw TAP bytes, address). fan_send accepts raw TAP
    bytes first. Only successful returns mark raw input or fanout completion.
    close() persists the bounded summary through Probe's existing exit hook.
    """
    probe = TruthProbe(path)
    if metadata is not None:probe.metadata['connection']=copy.deepcopy(metadata)
    wrapped = dict(operations)
    stages = dict(recv='tap.recv', parse='tap.parse', stats_add='tap.stats',
                  csv_write='tap.csv', fan_send='fanout.send')
    for key, name in stages.items():
        if key in wrapped and wrapped[key] is not None:
            wrapped[key] = probe.wrap(name, wrapped[key])
    if wrapped.get('recv') is not None:
        receive = wrapped['recv']
        @functools.wraps(receive)
        def received(*args, **kwargs):
            probe.before_receive()
            result = receive(*args, **kwargs)
            probe.input(result[0])
            return result
        wrapped['recv'] = received
    if wrapped.get('fan_send') is not None:
        send = wrapped['fan_send']
        @functools.wraps(send)
        def sent(*args, **kwargs):
            data=args[0] if args else kwargs.get('data')
            start=time.monotonic_ns();probe.send_attempt()
            try:result = send(*args, **kwargs)
            except Exception as exc:
                probe.send_error(data,start,exc)
                raise
            probe.fanout_completed(data)
            return result
        wrapped['fan_send'] = sent
    if sink is not None:
        for attribute, name in (('pub_clock', 'truth.clock_publish'),
                                ('pub_rtf', 'truth.rtf_publish'),
                                ('pub_odom', 'truth.odom_publish')):
            publisher = getattr(sink, attribute, None)
            if publisher is not None:
                publisher.publish = probe.wrap(name, publisher.publish)
        transform = getattr(sink, 'tf', None)
        if transform is not None:
            transform.sendTransform = probe.wrap('truth.tf_send', transform.sendTransform)
        sink.publish = probe.wrap('truth.publish', sink.publish)
        sink.spin_once = probe.wrap('truth.spin_once', sink.spin_once)
    return wrapped, probe
