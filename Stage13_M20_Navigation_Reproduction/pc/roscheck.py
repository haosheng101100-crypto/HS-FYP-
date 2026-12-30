import rclpy,sys,time
from std_msgs.msg import String
rclpy.init()
n=rclpy.create_node('m20_check_'+sys.argv[1])
rx=[]
if sys.argv[1]=='rx': sub=n.create_subscription(String,'m20_probe',lambda m:rx.append(m.data),10)
else: pub=n.create_publisher(String,'m20_probe',10)
until=time.monotonic()+6
while not rx and time.monotonic()<until:
 if sys.argv[1]=='tx':pub.publish(String(data='local_ok'))
 rclpy.spin_once(n,timeout_sec=.1)
print(sys.argv[1],rx,flush=True)
n.destroy_node();rclpy.shutdown()
