"""Truth boundary diagnostics preserve delivery and retain only bounded evidence."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

SRC = Path(__file__).resolve().parents[1] / "sim" / "src"
sys.path.insert(0, str(SRC))


class TruthDiagnosticsTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec("truth_diagnostics"),
                             "truth boundary diagnostics are missing")
        import truth_diagnostics
        self.module = truth_diagnostics
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "truth.json"

    def attach(self, operations, sink=None):
        wrapped, probe = self.module.attach(self.path, operations, sink)
        self.addCleanup(probe.close)
        return wrapped, probe

    def test_operations_preserve_results_arguments_exceptions_and_original_mapping(self):
        # Catches skipped calls, changed payloads/results, swallowed errors, or eager I/O.
        payload = b"TAP 0 1000 rest"
        received = (payload, ("127.0.0.1", 1))
        parsed = object()
        written = []
        failure = RuntimeError("write failed")
        def receive(size):
            self.assertEqual(size, 2048)
            return received
        def parse(data):
            self.assertIs(data, payload)
            return parsed
        def stats_add(sample):
            self.assertIs(sample, parsed)
            return sample
        def csv_write(line):
            written.append(line)
            raise failure
        operations = dict(recv=receive, parse=parse, stats_add=stats_add, csv_write=csv_write)
        wrapped, probe = self.attach(operations)
        self.assertIs(operations['recv'], receive)
        self.assertIs(wrapped['recv'](2048), received)
        self.assertIs(wrapped['parse'](payload), parsed)
        self.assertIs(wrapped['stats_add'](parsed), parsed)
        with self.assertRaises(RuntimeError) as caught:
            wrapped['csv_write']("line")
        self.assertIs(caught.exception, failure)
        self.assertEqual(written, ["line"])
        self.assertFalse(self.path.exists())
        summary = probe.summary()
        self.assertEqual(summary['input']['count'], 1)
        for stage in ('tap.recv', 'tap.parse', 'tap.stats', 'tap.csv'):
            self.assertEqual(summary['stages'][stage]['calls'], 1)
            event = summary['stages'][stage]['largest'][0]
            self.assertGreaterEqual(event['end_ns'], event['start_ns'])
            self.assertGreaterEqual(event['thread_cpu_ms'], 0)
        probe.close()
        self.assertEqual(json.loads(self.path.read_text())['input']['count'], 1)

    def test_raw_and_fanout_streams_record_completion_independently_and_are_bounded(self):
        # Catches fanout incorrectly marking raw input or observing before a send succeeds.
        source = iter(range(1000, 26000, 1000))
        delivered = []
        def receive(size):
            return (f"TAP 0 {next(source)} rest".encode(), ("127.0.0.1", 2))
        def send(data, destination):
            delivered.append((data, destination))
            return len(data)
        wrapped, probe = self.attach(dict(recv=receive, fan_send=send))
        for index in range(25):
            data, _ = wrapped['recv'](2048)
            if index % 2 == 0:
                self.assertEqual(wrapped['fan_send'](data, ('127.0.0.1', 3)), len(data))
        self.assertEqual(len(delivered), 13)
        summary = probe.summary()
        self.assertEqual(summary['input']['count'], 25)
        self.assertEqual(summary['fanout']['count'], 13)
        self.assertEqual(len(summary['input']['largest']), 8)
        self.assertEqual(len(summary['fanout']['largest']), 8)
        self.assertEqual(summary['fanout']['last']['source_us'], 25000)
        self.assertIn('thread_cpu_ns', summary['fanout']['last'])
        self.assertEqual(summary['stages']['fanout.send']['calls'], 13)
        self.assertEqual(summary['stages']['truth.loop_work']['calls'], 24)
        self.assertIn('thread_cpu_ms', summary['input']['largest'][0])
        self.assertIn('tid', summary['input']['largest'][0])
        self.assertEqual(len(summary['stages']['fanout.send']['largest']), 8)
        summary['fanout']['largest'].clear()
        self.assertEqual(len(probe.summary()['fanout']['largest']), 8)

    def test_failed_receive_and_send_do_not_create_successful_stream_boundaries(self):
        # Catches phantom packet/completion observations on socket failures.
        failure = OSError("network unavailable")
        def fail(*args):
            raise failure
        wrapped, probe = self.attach(dict(recv=fail, fan_send=fail))
        for operation, arguments in ((wrapped['recv'], (2048,)),
                                     (wrapped['fan_send'], (b'TAP 0 1000 rest', ('127.0.0.1', 3)))):
            with self.assertRaises(OSError) as caught:
                operation(*arguments)
            self.assertIs(caught.exception, failure)
        summary = probe.summary()
        self.assertEqual(summary['input']['count'], 0)
        self.assertEqual(summary['fanout']['count'], 0)
        self.assertEqual(summary['stages']['tap.recv']['calls'], 1)
        self.assertEqual(summary['stages']['fanout.send']['calls'], 1)

    def test_failed_fanout_keeps_bounded_errno_source_and_attempt_evidence(self):
        def fail(*args):raise BlockingIOError(11, 'temporarily unavailable')
        wrapped, probe = self.attach(dict(fan_send=fail))
        for stamp in range(20):
            with self.assertRaises(BlockingIOError):
                wrapped['fan_send'](f'TAP 0 {stamp} rest'.encode(), ('127.0.0.1',3))
        state=probe.summary()['fanout']
        self.assertEqual(state['attempts'],20);self.assertEqual(state['failures'],20)
        self.assertEqual(state['count'],0);self.assertEqual(len(state['errors']),8)
        self.assertEqual(state['errors'][0]['errno'],11)
        self.assertIsInstance(state['errors'][0]['source_us'],int)
        self.assertGreaterEqual(state['errors'][0]['end_ns'],state['errors'][0]['start_ns'])

    def test_local_work_boundary_excludes_subsequent_receive_timeout(self):
        _,probe=self.attach({})
        with patch.object(self.module.time,'monotonic_ns',return_value=1000000):
            probe.input(b'TAP 0 1000 rest')
        with patch.object(self.module.time,'monotonic_ns',return_value=76000000):
            probe.before_receive()
        with patch.object(self.module.time,'monotonic_ns',return_value=600000000):
            probe.before_receive()
        state=probe.summary()['stages']['truth.loop_work']
        self.assertEqual(state['calls'],1);self.assertEqual(state['max_wall_ms'],75.)

    def test_sink_wrappers_preserve_delivery_and_nested_stage_evidence(self):
        # ROS is an external dependency; this double exercises the real wrapper nesting.
        delivered = []
        token = object()
        class Publisher:
            def __init__(self, name): self.name = name
            def publish(self, message):
                delivered.append((self.name, message))
                return token
        class Transform:
            def sendTransform(self, message):
                delivered.append(('tf', message))
                return token
        class Sink:
            def __init__(self):
                self.pub_clock = Publisher('clock')
                self.pub_rtf = Publisher('rtf')
                self.pub_odom = Publisher('odom')
                self.tf = Transform()
            def publish(self, message):
                self.pub_clock.publish(message)
                self.pub_rtf.publish(message)
                self.pub_odom.publish(message)
                return self.tf.sendTransform(message)
            def spin_once(self): return token
        sink = Sink()
        _, probe = self.attach({}, sink)
        message = object()
        self.assertIs(sink.publish(message), token)
        self.assertIs(sink.spin_once(), token)
        self.assertEqual(delivered, [('clock', message), ('rtf', message), ('odom', message), ('tf', message)])
        stages = probe.summary()['stages']
        for name in ('truth.clock_publish', 'truth.rtf_publish', 'truth.odom_publish',
                     'truth.tf_send', 'truth.publish', 'truth.spin_once'):
            self.assertEqual(stages[name]['calls'], 1)
        self.assertEqual(probe.active, {})

    def test_metadata_reports_inherited_runtime_without_mutating_environment_or_claiming_sensor_mode(self):
        # Catches accidental transport reconfiguration and unbounded/unavailable map evidence.
        maps = Path(self.directory.name) / 'maps'
        maps.write_text('1-2 rw-s 0 00:01 1 /dev/shm/fastrtps_port42\n'
                        '3-4 rw-s 0 00:01 1 /dev/shm/fastrtps_port42\n'
                        '5-6 r-xp 0 00:01 2 /lib/libfastrtps.so\n')
        initial = {'ROS_LOCALHOST_ONLY': '1', 'RMW_FASTRTPS_PUBLICATION_MODE': 'SYNCHRONOUS',
                   'STAGE12_SENSOR_TRANSPORT': 'udp_loopback'}
        with patch.dict(os.environ, initial, clear=True), patch.object(self.module, '_PROC_MAPS_PATH', maps):
            _, probe = self.attach({})
            self.assertEqual(dict(os.environ), initial)
        metadata = probe.summary()['metadata']
        self.assertEqual(metadata['role'], 'truth_rx')
        self.assertEqual(metadata['effective_environment']['RMW_FASTRTPS_PUBLICATION_MODE'], 'SYNCHRONOUS')
        self.assertNotIn('sensor_publication_mode', metadata)
        self.assertNotIn('mode', metadata['proc_maps'])
        self.assertEqual(metadata['proc_maps']['fastrtps_shm_mappings'], ['/dev/shm/fastrtps_port42'])
        with patch.object(self.module, '_PROC_MAPS_PATH', maps), patch.object(self.module, '_MAX_MAPS_BYTES', 50):
            _, bounded = self.attach({})
        self.assertTrue(bounded.summary()['metadata']['proc_maps']['maps_truncated'])
        with patch.object(self.module, '_PROC_MAPS_PATH', maps.with_name('absent')):
            _, unavailable = self.attach({})
        self.assertIn('FileNotFoundError', unavailable.summary()['metadata']['proc_maps']['maps_error'])


if __name__ == '__main__':
    unittest.main()
