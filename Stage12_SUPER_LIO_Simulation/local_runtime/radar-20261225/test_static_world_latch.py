"""Real DDS late-join test; no physics or flight is started."""
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message
from visualization_msgs.msg import MarkerArray

ROOT = Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')


class StaticWorldLatchTest(unittest.TestCase):
    def test_single_publication_survives_late_join_and_resubscription(self):
        topic = '/static_world_latch_regression'
        batch=os.environ.get('STAGE12_TEST_BATCH')=='1'
        command=[sys.executable, str(ROOT/'sim/src/world_markers.py'),
            '--world', str(ROOT/'sim/worlds/forest_rect14x10_dense.yaml'),
            '--topic', topic, '--publish-once']
        if batch:command.append('--batch-prisms')
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        node = None
        try:
            deadline=time.monotonic()+3
            while time.monotonic()<deadline:
                if child.poll() is not None:
                    self.fail('static-once publisher is unavailable: '+child.stdout.read())
                time.sleep(.05)
            rclpy.init()
            node=rclpy.create_node('static_world_latch_regression')
            qos=QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
            def receive():
                messages=[]
                subscription=node.create_subscription(MarkerArray,topic,messages.append,qos)
                deadline=time.monotonic()+3
                while not messages and time.monotonic()<deadline:
                    rclpy.spin_once(node,timeout_sec=.1)
                self.assertTrue(messages,'late subscriber must receive retained world')
                deadline=time.monotonic()+1.5
                while time.monotonic()<deadline:
                    rclpy.spin_once(node,timeout_sec=.1)
                self.assertEqual(len(messages),1,'unchanged world must not be reserialized repeatedly')
                node.destroy_subscription(subscription)
                return messages[0]
            first=receive()
            second=receive()
            self.assertEqual(len(first.markers),3 if batch else 3416)
            if batch:
                mesh=next(m for m in first.markers if m.type==m.TRIANGLE_LIST)
                self.assertEqual(len(mesh.points),3414*36)
            self.assertEqual(serialize_message(first),serialize_message(second))
            self.assertIsNone(child.poll())
        finally:
            if node is not None:
                node.destroy_node()
                rclpy.shutdown()
            child.terminate()
            try:
                child.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill();child.communicate()


if __name__=='__main__':
    unittest.main()
