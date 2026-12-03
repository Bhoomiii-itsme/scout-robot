import math, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
class T(Node):
    def __init__(s):
        super().__init__('yaw_tracker'); s.p=None; s.tot=0.0
        s.create_subscription(Odometry,'/wheel/odom',s.cb,10)
    def cb(s,m):
        q=m.pose.pose.orientation; y=2*math.atan2(q.z,q.w)
        if s.p is not None:
            d=math.atan2(math.sin(y-s.p),math.cos(y-s.p)); s.tot+=d
            print(f'odom yaw total: {math.degrees(s.tot):8.1f} deg', end='\r')
        s.p=y
rclpy.init(); rclpy.spin(T())
