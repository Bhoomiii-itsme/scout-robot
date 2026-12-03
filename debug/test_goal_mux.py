"""goal_mux against a FAKE Nav2 server (/test_nav2/navigate_to_pose). Real Nav2 is never touched."""
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

S = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED', -1: 'REJECTED', 0: 'PENDING'}


class FakeNav2(Node):
    def __init__(self):
        super().__init__('fake_nav2')
        self.received = []
        self.duration = {}           # x -> seconds to run before success
        ActionServer(self, NavigateToPose, '/test_nav2/navigate_to_pose', self.execute,
                     goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=lambda h: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())

    def execute(self, h):
        x = round(h.request.pose.pose.position.x, 2)
        self.received.append(x)
        end = time.time() + self.duration.get(x, 0.5)
        while time.time() < end:
            if h.is_cancel_requested:
                h.canceled()
                return NavigateToPose.Result()
            time.sleep(0.05)
        h.succeed()
        return NavigateToPose.Result()


class Tester(Node):
    def __init__(self):
        super().__init__('mux_tester')
        cb = ReentrantCallbackGroup()
        self.c = {s: ActionClient(self, NavigateToPose, f'/{s}/navigate_to_pose', callback_group=cb)
                  for s in ('operator', 'agent', 'explore')}
        self.stop = self.create_publisher(Bool, '/test_safety_stop', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.explore_ok = self.create_publisher(Bool, '/test_explore_approved', latched)

    def send(self, src, x):
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'odom'
        g.pose.pose.position.x = float(x)
        g.pose.pose.orientation.w = 1.0
        out = {'status': 0, 'handle': None}
        ev = threading.Event()

        def on_resp(f):
            h = f.result()
            out['handle'] = h
            if not h.accepted:
                out['status'] = -1
                ev.set()
                return
            h.get_result_async().add_done_callback(lambda r: (out.__setitem__('status', r.result().status), ev.set()))
        self.c[src].send_goal_async(g).add_done_callback(on_resp)
        out['ev'] = ev
        return out


def wait(o, t=10.0):
    o['ev'].wait(t)
    return S.get(o['status'], o['status'])


rclpy.init()
fake, t = FakeNav2(), Tester()
ex = MultiThreadedExecutor(num_threads=8)
ex.add_node(fake); ex.add_node(t)
threading.Thread(target=ex.spin, daemon=True).start()
mux = subprocess.Popen(['ros2', 'run', 'agent_nodes', 'goal_mux', '--ros-args',
                        '-p', 'nav2_action:=/test_nav2/navigate_to_pose',
                        '-p', 'safety_stop_topic:=/test_safety_stop',
                        '-p', 'explore_approved_topic:=/test_explore_approved'],
                       stdout=open('/tmp/goal_mux_test.log', 'w'), stderr=subprocess.STDOUT)
for c in t.c.values():
    c.wait_for_server(timeout_sec=15)
ok = True


def check(name, cond):
    global ok
    ok &= bool(cond)
    print(('PASS ' if cond else 'FAIL ') + name)


r = wait(t.send('agent', 1.0))
check(f'agent goal forwarded and succeeds ({r}, nav2 got {fake.received})', r == 'SUCCEEDED' and fake.received == [1.0])

e = t.send('explore', 1.5)
check(f'explore rejected before the operator approved ({wait(e, 3)})', e['status'] == -1)
t.explore_ok.publish(Bool(data=True)); time.sleep(1.0)

fake.duration[2.0] = 30
e = t.send('explore', 2.0); time.sleep(1.0)
a = t.send('agent', 3.0)
re_, ra = wait(e), wait(a)
check(f'agent preempts explore (explore={re_}, agent={ra})', re_ == 'ABORTED' and ra == 'SUCCEEDED')

fake.duration[4.0] = 30
a = t.send('agent', 4.0); time.sleep(1.0)
e = t.send('explore', 5.0)
check(f'explore rejected while agent goal active ({wait(e, 3)})', e['status'] == -1)
o = t.send('operator', 6.0)
ra, ro = wait(a), wait(o)
check(f'operator preempts agent (agent={ra}, operator={ro})', ra == 'ABORTED' and ro == 'SUCCEEDED')

fake.duration[7.0] = 30
a = t.send('agent', 7.0); time.sleep(1.0)
a['handle'].cancel_goal_async()
check(f'cancel from caller reaches Nav2 ({wait(a)})', a['status'] == GoalStatus.STATUS_CANCELED)

fake.duration[8.0] = 30
a = t.send('agent', 8.0); time.sleep(1.0)
for _ in range(3):
    t.stop.publish(Bool(data=True)); time.sleep(0.1)
check(f'safety stop cancels active goal ({wait(a)})', a['status'] == GoalStatus.STATUS_ABORTED)
b = t.send('agent', 9.0)
check(f'new goal rejected during safety stop ({wait(b, 3)})', b['status'] == -1)
for _ in range(3):
    t.stop.publish(Bool(data=False)); time.sleep(0.1)
c = t.send('agent', 10.0)
check(f'goals accepted again after stop clears ({wait(c)})', c['status'] == GoalStatus.STATUS_SUCCEEDED)

fake.duration[11.0] = 30
e = t.send('explore', 11.0); time.sleep(1.0)
t.explore_ok.publish(Bool(data=False))
check(f'withdrawn approval cancels the explore goal ({wait(e)})', e['status'] == GoalStatus.STATUS_ABORTED)

mux.terminate(); mux.wait()
print('nav2 received:', fake.received)
print('RESULT', 'PASS' if ok else 'FAIL')
rclpy.shutdown()
