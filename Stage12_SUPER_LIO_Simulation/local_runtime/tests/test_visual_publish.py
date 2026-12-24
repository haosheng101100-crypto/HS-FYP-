import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch, Mock

import rclpy
from nav_msgs.msg import Odometry

SOURCE=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm/scripts/viz_bridge.py')
spec=importlib.util.spec_from_file_location('stage12_viz',SOURCE)
viz=importlib.util.module_from_spec(spec)
spec.loader.exec_module(viz)

class Publisher:
    def __init__(self): self.count=0; self.last=None
    def publish(self,message): self.count+=1; self.last=message

class Node:
    def __init__(self,*args): self.pubs={}; self.subs={}; self.timers=[]
    def create_publisher(self,kind,topic,qos):
        pub=Publisher(); self.pubs[topic]=pub; return pub
    def create_subscription(self,kind,topic,callback,qos): self.subs[topic]=callback
    def create_timer(self,period,callback): self.timers.append(callback)
    def get_logger(self): return Mock()

class VisualPublishTest(unittest.TestCase):
    def test_full_path_is_published_on_display_tick_without_losing_samples(self):
        node=Node()
        def exercise(_):
            cb=node.subs['/sim/truth/odom']; pub=node.pubs['/viz/truth_path']
            for i in range(100):
                m=Odometry();m.header.frame_id='world_w';m.pose.pose.position.x=float(i); cb(m)
            self.assertEqual(pub.count,0,'full path must not be serialized for each input sample')
            self.assertTrue(node.timers)
            for tick in node.timers:tick()
            self.assertEqual(pub.count,1)
            self.assertEqual(len(pub.last.poses),100)
            self.assertEqual(pub.last.poses[-1].pose.position.x,99.)
            self.assertEqual(pub.last.header.frame_id,'world_w')
            for tick in node.timers:tick()
            self.assertEqual(pub.count,1,'unchanged paths need no repeat serialization')
        with patch('rclpy.init'),patch('rclpy.node.Node',return_value=node),patch('rclpy.spin',side_effect=exercise),patch.object(sys,'argv',['viz_bridge.py']):
            viz.main()

if __name__=='__main__':unittest.main()
