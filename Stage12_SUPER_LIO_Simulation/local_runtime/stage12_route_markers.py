#!/usr/bin/env python3
"""Read-only RViz annotations: original mission waypoints and actual TAP position."""
import argparse
from collections import deque
import math
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

ap=argparse.ArgumentParser()
ap.add_argument('--world',required=True)
args=ap.parse_args()
world=yaml.safe_load(Path(args.world).read_text())
mission=world['mission']
points=[[world['spawn']['x'],world['spawn']['y'],mission['takeoff_alt']]]+mission['corners']
rclpy.init()
node=Node('stage12_visual_annotations')
q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub=node.create_publisher(MarkerArray,'/stage12/visual_mission',q)
latest=None
speed=0.
trail=deque(maxlen=1500)

def receive(msg):
    global latest,speed
    latest=msg.pose.pose
    v=msg.twist.twist.linear
    speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
    p=latest.position
    xyz=(float(p.x),float(p.y),float(p.z))
    if not trail or math.dist(xyz,trail[-1])>=0.08:
        trail.append(xyz)

node.create_subscription(Odometry,'/sim/truth/odom',receive,QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))

def marker(ns,i,kind):
    m=Marker()
    m.header.frame_id='world_w'
    m.ns=ns;m.id=i;m.type=kind;m.action=Marker.ADD
    m.pose.orientation.w=1.
    return m

def color(m,r,g,b,a=1.):
    m.color.r,m.color.g,m.color.b,m.color.a=r,g,b,a

def publish():
    a=MarkerArray()
    line=marker('nominal_waypoint_line',0,Marker.LINE_STRIP)
    line.scale.x=.055;color(line,1.,.65,.15,.85)
    for x,y,z in points:line.points.append(Point(x=float(x),y=float(y),z=float(z)))
    a.markers.append(line)
    for i,(x,y,z) in enumerate(points):
        p=marker('waypoints',i,Marker.SPHERE)
        p.pose.position.x=float(x);p.pose.position.y=float(y);p.pose.position.z=float(z)
        p.scale.x=p.scale.y=p.scale.z=.30;color(p,1.,.72,.14)
        a.markers.append(p)
        t=marker('waypoint_labels',i,Marker.TEXT_VIEW_FACING)
        t.pose.position.x=float(x);t.pose.position.y=float(y);t.pose.position.z=float(z)+.65
        t.scale.z=.35;t.text='WP '+str(i+1);color(t,1.,.86,.40)
        a.markers.append(t)
    if latest is not None:
        m=marker('truth_aircraft',0,Marker.SPHERE)
        m.pose=latest;m.scale.x=m.scale.y=.85;m.scale.z=.32;color(m,.08,1.,.36)
        a.markers.append(m)
        t=marker('truth_label',0,Marker.TEXT_VIEW_FACING)
        t.pose.position.x=latest.position.x;t.pose.position.y=latest.position.y;t.pose.position.z=latest.position.z+1.05
        t.scale.z=.55;t.text=f'UAV | {speed:.1f} m/s | z={latest.position.z:.1f} m';color(t,.3,1.,.5)
        a.markers.append(t)
        flown=marker('actual_truth_trail',0,Marker.LINE_STRIP)
        flown.scale.x=.11;color(flown,.08,1.,.36,.95)
        for x,y,z in trail: flown.points.append(Point(x=x,y=y,z=z))
        a.markers.append(flown)
    pub.publish(a)

node.create_timer(.2,publish)
print(f'Visual mission: {len(points)} waypoints; actual UAV pose from TAP',flush=True)
try:rclpy.spin(node)
except KeyboardInterrupt:pass
finally:node.destroy_node();rclpy.shutdown()
