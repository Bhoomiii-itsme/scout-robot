"""Autonomous mode, person at a never-used spot (bearing given) -> is INVESTIGATE produced? Then stop."""
import sys, time, rclpy
from rclpy.node import Node
from std_msgs.msg import String
from custom_msgs.msg import AgentDecision, SemanticObject, SemanticScene
from geometry_msgs.msg import Twist
b = float(sys.argv[1]); d = float(sys.argv[2]) if len(sys.argv) > 2 else 2.2
rclpy.init(); n = Node('probe_investigate'); dec, cv = [], [0]
n.create_subscription(AgentDecision, '/agent_decisions', lambda m: dec.append(m), 10)
n.create_subscription(Twist, '/cmd_vel', lambda m: cv.__setitem__(0, cv[0] + 1), 10)
q = n.create_publisher(String, '/user_query', 10); sp = n.create_publisher(SemanticScene, '/semantic_descriptions', 10)
def spin(s):
    e = time.time() + s
    while time.time() < e: rclpy.spin_once(n, timeout_sec=0.05)
spin(1.5); q.publish(String(data='switch to autonomous mode')); spin(2.5)
m = SemanticScene(); m.header.frame_id = 'camera_color_frame'; m.header.stamp = n.get_clock().now().to_msg()
o = SemanticObject(); o.object_id = f'probe_{int(time.time())}'; o.class_label = 'person'; o.confidence = 0.9
o.distance_m = d; o.bearing_rad = b; o.description = 'a person'; m.objects.append(o); sp.publish(m); spin(3.0)
print('decisions:', [(x.decision_type, x.object_id, round(x.target_pose.pose.position.x, 2), round(x.target_pose.pose.position.y, 2)) for x in dec])
q.publish(String(data='stop')); spin(3.0); print('/cmd_vel msgs:', cv[0])
