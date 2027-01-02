import rclpy, time
from geometry_msgs.msg import PoseStamped
from ament_index_python.packages import get_package_prefix
import os
assert os.environ['ROS_DISTRO']=='humble'
print(get_package_prefix('rclpy'))
rclpy.init()
a=rclpy.create_node('m20_pose_tx')
b=rclpy.create_node('m20_pose_rx')
out=[]
sub=b.create_subscription(PoseStamped,'/stage13_env_probe',out.append,10)
pub=a.create_publisher(PoseStamped,'/stage13_env_probe',10)
p=PoseStamped()
p.pose.orientation.w=1.
p.pose.position.z=0.13
for _ in range(50):
 pub.publish(p)
 rclpy.spin_once(b,timeout_sec=.1)
 if out:break
a.destroy_node()
b.destroy_node()
rclpy.shutdown()
assert out and out[0]==p
print("Humble local pose roundtrip PASS")
