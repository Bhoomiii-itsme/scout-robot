"""Offline test of the base_controller motor lock (no real serial port)."""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from robot_base.base_controller import BaseController


class FakeSerial:
    def __init__(self):
        self.lines = []
    def write(self, b):
        self.lines.append(b.decode().strip())
    in_waiting = 0
    def close(self):
        pass


def run(enabled):
    node = BaseController() if enabled is None else None
    return node


rclpy.init()
ok = True
# 1) default: locked
n = BaseController()
n.port = '/nonexistent'
n.ser = FakeSerial()
t = Twist(); t.linear.x = 0.2; t.angular.z = 0.5
for _ in range(5):
    n.cmd_vel_cb(t)
n.resend_cmd()
print('default motors_enabled =', n.motors_enabled)
print('sent:', sorted(set(n.ser.lines)))
ok &= (n.motors_enabled is False) and all(l.startswith('v,0.000,0.000*') for l in n.ser.lines)
# 2) runtime unlock must be refused
r = n.set_parameters([Parameter('motors_enabled', Parameter.Type.BOOL, True)])[0]
print('runtime set successful =', r.successful, '|', r.reason)
ok &= (not r.successful) and n.motors_enabled is False
n.ser.lines.clear(); n.cmd_vel_cb(t)
ok &= n.ser.lines[0].startswith('v,0.000,0.000*')
n.destroy_node()
# 3) explicit unlock at startup (fake serial only) passes the command through
n2 = rclpy.create_node  # noqa
from rclpy.context import Context
n2 = BaseController.__new__(BaseController)
rclpy.shutdown()
rclpy.init(args=['--ros-args', '-p', 'motors_enabled:=true', '-p', 'serial_port:=/nonexistent'])
n2 = BaseController(); n2.ser = FakeSerial(); n2.cmd_vel_cb(t)
print('unlocked sends:', n2.ser.lines[0])
ok &= not n2.ser.lines[0].startswith('v,0.000,0.000')
n2.destroy_node(); rclpy.shutdown()
print('RESULT:', 'PASS' if ok else 'FAIL')
