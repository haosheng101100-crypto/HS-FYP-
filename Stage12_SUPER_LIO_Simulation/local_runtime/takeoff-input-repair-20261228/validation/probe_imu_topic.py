"""Independent ROS receive timing; stores a bounded summary, never a full IMU stream."""
import argparse
import json
from pathlib import Path
import signal
import sys
import time

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'))
from imu_delivery import ImuDeliveryStats
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from sensor_msgs.msg import Imu

parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
args=parser.parse_args();stop=False
def stop_now(*unused):
    global stop
    stop=True
signal.signal(signal.SIGTERM,stop_now);signal.signal(signal.SIGINT,stop_now)
rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
node=rclpy.create_node('stage12_independent_imu_receive_probe')
stats=ImuDeliveryStats();first=last=None
def received(message):
    global first,last
    stamp=message.header.stamp.sec*1000000+message.header.stamp.nanosec//1000
    if first is None:first=stamp
    last=stamp;stats.observe(stamp)
qos=QoSProfile(depth=1000,history=HistoryPolicy.KEEP_LAST,reliability=ReliabilityPolicy.BEST_EFFORT)
subscription=node.create_subscription(Imu,'/livox/imu',received,qos)
started=time.monotonic()
try:
    while not stop:rclpy.spin_once(node,timeout_sec=.1)
finally:
    result=stats.summary();result['received_count']=result.pop('published')
    result.update(measurement='independent ROS subscriber callback timing',
                  first_source_us=first,last_source_us=last,wall_duration_s=time.monotonic()-started)
    Path(args.output).write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    node.destroy_node();rclpy.shutdown()
    print(json.dumps(result,ensure_ascii=False))
