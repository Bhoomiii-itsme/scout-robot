#!/usr/bin/env python3
"""Scout web console: a light HTTP(S) + Server-Sent-Events bridge between ROS 2 and a browser.

Why not rosbridge: DDS is loopback-only, the CPU is near its limit, and this node needs only the
Python standard library + rclpy + numpy + cv2 (already in the container). Nothing to download.

    browser  <--HTTP(S) / SSE-->  web_console (this node, on the Jetson)  <--loopback DDS-->  ROS graph

Endpoints
  GET  /                 the page (static files from share/scout_web/static)
  GET  /events           Server-Sent Events: 'state' once a second + 'caption'/'response'/'alert'/... at once
  GET  /map.png          RTAB-Map occupancy grid as a PNG in the page's colours (re-encoded at most every map_period_s)
  GET  /image/color.jpg  small colour snapshot   } each image subscription exists only while someone is
  GET  /image/depth.jpg  colourised depth image  } polling it (5 s), so a closed tab costs nothing
  POST /api/command      {"text": "..."} -> /user_query (query_node). See MOTION RULE.
  POST /api/stop         "stop" -> /user_query. Always allowed.
  POST /api/describe     std_msgs/Empty -> /vlm/trigger (ask the VLM for a caption now)

MOTION RULE (never weakened by the page):
  This node never publishes /cmd_vel or any action goal. Operator text goes to /user_query only, so any
  goal still goes query_node -> /operator/navigate_to_pose -> goal_mux -> Nav2 -> cmd_vel_gate.
  On top of that, text that would make the robot move (NAVIGATE, or switching to AUTONOMOUS mode,
  parsed with the same IntentParser that query_node uses) is REFUSED here unless ALL of these hold:
    * parameter allow_motion_commands is true (read-only, default false),
    * /cmd_vel_gate/state is FORWARDING (the gate was started with motion_enabled:=true),
    * /base_controller/motors_enabled is True and fresh (< 3 s old).
  Anything unknown counts as locked.

CPU: heavy subscriptions (/tf, odometry, /map, camera) exist only while a browser is connected
(created/destroyed by a 1 Hz timer in the executor thread). With no viewer the node only listens to a
few small String topics.
"""
from __future__ import annotations

import json
import math
import mimetypes
import os
import queue
import ssl
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional
from urllib.parse import urlparse

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, String
from tf2_msgs.msg import TFMessage

try:
    import cv2
except Exception:  # pragma: no cover - page still works without map/camera images
    cv2 = None

from scout_web.command_filter import MotionGuard, clean_text

try:
    from custom_msgs.msg import Alert as AlertMsg
    from custom_msgs.msg import NavResult as NavResultMsg
    from custom_msgs.msg import SemanticScene as SemanticSceneMsg
except Exception:  # pragma: no cover
    AlertMsg = NavResultMsg = SemanticSceneMsg = None

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)

# Map colours (RGB): cream for free space, khaki for unknown, dark olive for walls.
_LUT = np.zeros((102, 3), np.uint8)          # index = value + 1  (-1 .. 100)
_LUT[0] = (226, 221, 201)                      # unknown
for _v in range(0, 101):
    if _v <= 20:
        _LUT[_v + 1] = (252, 250, 242)         # free
    elif _v < 65:
        _LUT[_v + 1] = (196, 203, 160)         # maybe (light sage)
    else:
        _LUT[_v + 1] = (66, 77, 28)            # occupied


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _read_proc() -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    try:
        with open('/proc/loadavg') as f:
            out['load1'] = float(f.read().split()[0])
        out['cpus'] = os.cpu_count()
    except Exception:
        pass
    try:
        mem = {}
        with open('/proc/meminfo') as f:
            for line in f:
                k, v = line.split(':', 1)
                mem[k] = int(v.split()[0])
        out['mem_used_mb'] = (mem['MemTotal'] - mem['MemAvailable']) // 1024
        out['mem_total_mb'] = mem['MemTotal'] // 1024
    except Exception:
        pass
    try:
        base = '/sys/devices/virtual/thermal'
        for z in sorted(os.listdir(base)):
            if not z.startswith('thermal_zone'):
                continue
            with open(f'{base}/{z}/type') as f:
                typ = f.read().strip()
            if typ in ('CPU-therm', 'GPU-therm'):
                with open(f'{base}/{z}/temp') as f:
                    out[typ.split('-')[0].lower() + '_temp_c'] = int(f.read()) / 1000.0
    except Exception:
        pass
    return out


# Depth colours (BGR): near = amber, mid = sage/olive, far = dark olive; no return = khaki.
_DEPTH_STOPS = [(0.0, (26, 129, 183)), (0.35, (160, 203, 196)), (0.7, (42, 122, 107)), (1.0, (18, 54, 46))]
_DEPTH_LUT = np.zeros((256, 3), np.uint8)
for _i in range(256):
    _f = _i / 255.0
    for (_a, _ca), (_b, _cb) in zip(_DEPTH_STOPS, _DEPTH_STOPS[1:]):
        if _a <= _f <= _b:
            _t = (_f - _a) / (_b - _a)
            _DEPTH_LUT[_i] = [round(_ca[k] + (_cb[k] - _ca[k]) * _t) for k in range(3)]
            break


def color_to_bgr(msg):
    ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
    if ch is None:
        return None
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    if ch == 1:
        return cv2.cvtColor(img.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
    img = img.reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img


def depth_to_rgb(node, msg):
    if msg.encoding in ('16UC1', 'mono16'):
        d = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float32) / 1000.0
    elif msg.encoding == '32FC1':
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        d = np.nan_to_num(d, nan=0.0, posinf=0.0)
    else:
        return None
    h, w = d.shape
    c = d[h // 2 - 10:h // 2 + 10, w // 2 - 10:w // 2 + 10]
    c = c[c > 0]
    node.hub.set('depth', {'center_m': round(float(np.median(c)), 2) if c.size else None,
                           'valid': round(float(np.count_nonzero(d > 0)) / d.size, 2), 'w': w, 'h': h})
    idx = np.clip(d / float(node.g('depth_max_m')) * 255.0, 0, 255).astype(np.uint8)
    out = _DEPTH_LUT[idx]
    out[d <= 0] = (201, 221, 226)
    return out


class Hub:
    """Thread-safe state shared between the ROS thread and the HTTP threads."""

    def __init__(self, history: int = 40) -> None:
        self.lock = threading.Lock()
        self.state: Dict[str, Any] = {}
        self.seen: Dict[str, float] = {}           # topic -> monotonic time last received
        self.history = {k: deque(maxlen=history) for k in ('caption', 'response', 'alert', 'command', 'nav')}
        self.clients: Dict[int, queue.Queue] = {}
        self.last_client_activity = 0.0
        self.img_wanted = {'color': 0.0, 'depth': 0.0}   # kind -> monotonic time until wanted
        self.map_png: Optional[bytes] = None
        self.map_png_version = -1
        self.img_jpg: Dict[str, Optional[bytes]] = {'color': None, 'depth': None}

    def set(self, key: str, value: Any, topic: Optional[str] = None) -> None:
        with self.lock:
            self.state[key] = value
            if topic:
                self.seen[topic] = time.monotonic()

    def touch(self, topic: str) -> None:
        with self.lock:
            self.seen[topic] = time.monotonic()

    def event(self, kind: str, data: Dict[str, Any]) -> None:
        data = dict(data, t=time.time())
        with self.lock:
            if kind in self.history:
                self.history[kind].append(data)
            qs = list(self.clients.values())
        for q in qs:
            try:
                q.put_nowait((kind, data))
            except queue.Full:
                pass

    def add_client(self):
        q: queue.Queue = queue.Queue(maxsize=200)
        with self.lock:
            cid = id(q)
            self.clients[cid] = q
            self.last_client_activity = time.monotonic()
        return cid, q

    def drop_client(self, cid: int) -> None:
        with self.lock:
            self.clients.pop(cid, None)
            self.last_client_activity = time.monotonic()

    def viewers(self) -> int:
        with self.lock:
            return len(self.clients)

    def snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self.lock:
            s = json.loads(json.dumps(self.state, default=str))
            s['age'] = {k: round(now - v, 1) for k, v in self.seen.items()}
            s['viewers'] = len(self.clients)
        return s

    def histories(self) -> Dict[str, Any]:
        with self.lock:
            return {k: list(v) for k, v in self.history.items()}


class WebConsole(Node):
    def __init__(self, hub: Hub) -> None:
        super().__init__('web_console')
        ro = ParameterDescriptor(read_only=True)
        p = self.declare_parameter
        p('http_port', 8080, ro)
        p('https_port', 8443, ro)
        p('bind', '0.0.0.0', ro)
        p('cert_file', '/workspace/web_certs/scout.crt', ro)
        p('key_file', '/workspace/web_certs/scout.key', ro)
        p('static_dir', '', ro)
        p('access_pin', '', ro)                         # non-empty: POSTs need header X-Pin
        p('allow_motion_commands', False,
          ParameterDescriptor(read_only=True,
                              description='false = the page can never send a command that moves the robot'))
        p('floor_sensor_fitted', False, ro)             # front (floor-facing) depth sensor installed?
        p('map_topic', '/map', ro)
        p('odom_topic', '/odometry/filtered', ro)
        p('camera_topic', '/camera/color/image_raw', ro)
        p('depth_topic', '/camera/aligned_depth_to_color/image_raw', ro)
        p('depth_max_m', 4.0, ro)                       # colour scale of the depth image
        p('operator_panels', False, ro)                 # true = page also shows talk/VLM/alerts and accepts commands
        p('map_frame', 'map', ro)
        p('odom_frame', 'odom', ro)
        p('map_period_s', 2.0, ro)                     # re-encode the map PNG at most this often
        p('camera_period_s', 0.5, ro)
        p('camera_width', 320, ro)
        p('idle_unsubscribe_s', 15.0, ro)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.hub = hub
        self.allow_motion = bool(g('allow_motion_commands'))
        self.guard = MotionGuard(self.allow_motion)

        hub.set('config', {
            'allow_motion_commands': self.allow_motion,
            'floor_sensor_fitted': bool(g('floor_sensor_fitted')),
            'pin_required': bool(g('access_pin')),
            'https_port': int(g('https_port')),
            'http_port': int(g('http_port')),
            'map_frame': g('map_frame'),
            'operator_panels': bool(g('operator_panels')),
            'depth_max_m': float(g('depth_max_m')),
        })
        hub.set('gate', 'UNKNOWN')
        hub.set('motors_enabled', None)
        hub.set('safety', 'UNKNOWN')

        # ---- always-on, cheap subscriptions (small messages, low rate)
        self.create_subscription(String, '/vlm/caption', self.on_caption, 10)
        self.create_subscription(String, '/user_response', self.on_response, 10)
        self.create_subscription(String, '/safety/status', lambda m: self._str('safety', m, '/safety/status'), LATCHED)
        self.create_subscription(String, '/cmd_vel_gate/state', lambda m: self._str('gate', m, '/cmd_vel_gate/state'), LATCHED)
        self.create_subscription(String, '/goal_mux/active', lambda m: self._str('goal', m, '/goal_mux/active'), 10)
        self.create_subscription(String, '/agent_mode', lambda m: self._str('mode', m, '/agent_mode'), 10)
        self.create_subscription(Bool, '/base_controller/motors_enabled', self.on_motors, 10)
        self.create_subscription(Bool, '/safety/stop', self.on_safety_stop, 10)
        if AlertMsg is not None:
            self.create_subscription(AlertMsg, '/alerts', self.on_alert, 10)
            self.create_subscription(NavResultMsg, '/nav_result', self.on_nav_result, 10)
            self.create_subscription(SemanticSceneMsg, '/semantic_descriptions', self.on_scene, 10)

        self.query_pub = self.create_publisher(String, '/user_query', 10)
        self.trigger_pub = self.create_publisher(Empty, '/vlm/trigger', 10)

        # ---- viewer-gated subscriptions
        self.heavy = []
        self.img_subs = {'color': None, 'depth': None}
        self.img_last = {'color': 0.0, 'depth': 0.0}
        self.panels = bool(g('operator_panels'))
        self.map_to_odom = None              # (x, y, yaw, monotonic)
        self.odom_pose = None
        self.last_map_msg = None
        self.map_version = 0
        self.map_lock = threading.Lock()
        self.cmd_times: deque = deque(maxlen=10)
        self.last_describe = 0.0

        self.create_timer(1.0, self.housekeeping)
        if self.guard.parser is None:
            self.get_logger().warn('agent_nodes IntentParser not importable: every command except stop/status '
                                   'questions is refused while locked')
        self.get_logger().info(f'web_console: allow_motion_commands={self.allow_motion} '
                               f'(motion text refused unless gate FORWARDING and motors enabled)')

    # ------------------------------------------------------------ callbacks
    def _str(self, key: str, msg: String, topic: str) -> None:
        self.hub.set(key, msg.data, topic)

    def on_caption(self, msg: String) -> None:
        self.hub.touch('/vlm/caption')
        self.hub.event('caption', {'text': msg.data})

    def on_response(self, msg: String) -> None:
        self.hub.touch('/user_response')
        self.hub.event('response', {'text': msg.data})

    def on_motors(self, msg: Bool) -> None:
        self.hub.set('motors_enabled', bool(msg.data), '/base_controller/motors_enabled')

    def on_safety_stop(self, msg: Bool) -> None:
        self.hub.set('safety_stop', bool(msg.data), '/safety/stop')

    def on_alert(self, msg) -> None:
        self.hub.touch('/alerts')
        self.hub.event('alert', {'level': msg.level, 'event': msg.event, 'label': msg.class_label,
                                 'message': msg.message, 'mode': msg.mode})

    def on_nav_result(self, msg) -> None:
        self.hub.event('nav', {'success': bool(msg.success), 'status': msg.status})

    def on_scene(self, msg) -> None:
        objs = []
        for o in list(msg.objects)[:12]:
            objs.append({'id': o.object_id, 'label': o.class_label, 'conf': round(float(o.confidence), 2),
                         'dist': round(float(o.distance_m), 2) if o.distance_m > 0 else None,
                         'desc': o.description[:160]})
        self.hub.set('scene', {'summary': msg.scene_summary[:300], 'objects': objs}, '/semantic_descriptions')

    def on_tf(self, msg) -> None:
        mf, of = self.g('map_frame'), self.g('odom_frame')
        for t in msg.transforms:
            if t.header.frame_id.lstrip('/') == mf and t.child_frame_id.lstrip('/') == of:
                tr = t.transform
                self.map_to_odom = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation), time.monotonic())
                self.hub.touch('map->odom')

    def on_odom(self, msg) -> None:
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
        tw = msg.twist.twist
        pose = {'odom': [round(x, 3), round(y, 3), round(yaw, 3)],
                'v': round(tw.linear.x, 3), 'w': round(tw.angular.z, 3)}
        m = self.map_to_odom
        if m is not None and time.monotonic() - m[3] < 5.0:
            mx, my, myaw, _ = m
            c, s = math.cos(myaw), math.sin(myaw)
            pose['map'] = [round(mx + c * x - s * y, 3), round(my + s * x + c * y, 3),
                           round(math.atan2(math.sin(yaw + myaw), math.cos(yaw + myaw)), 3)]
        self.hub.set('pose', pose, self.g('odom_topic'))

    def on_map(self, msg) -> None:
        with self.map_lock:
            self.last_map_msg = msg
            self.map_version += 1
        i = msg.info
        self.hub.set('map', {'version': self.map_version, 'w': i.width, 'h': i.height,
                             'res': i.resolution, 'ox': i.origin.position.x, 'oy': i.origin.position.y,
                             'oyaw': yaw_of(i.origin.orientation), 'frame': msg.header.frame_id},
                     self.g('map_topic'))

    def on_image(self, kind: str, msg) -> None:
        now = time.monotonic()
        self.hub.touch(self.g('camera_topic' if kind == 'color' else 'depth_topic'))
        if cv2 is None or now - self.img_last[kind] < float(self.g('camera_period_s')):
            return
        self.img_last[kind] = now
        try:
            img = depth_to_rgb(self, msg) if kind == 'depth' else color_to_bgr(msg)
            if img is None:
                return
            w = int(self.g('camera_width'))
            if img.shape[1] > w:
                img = cv2.resize(img, (w, int(img.shape[0] * w / img.shape[1])), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if ok:
                self.hub.img_jpg[kind] = buf.tobytes()
        except Exception as exc:
            self.get_logger().warn(f'{kind} image encode failed: {exc}', throttle_duration_sec=10.0)

    # ------------------------------------------------------------ map PNG (called from HTTP threads)
    def map_png(self) -> Optional[bytes]:
        if cv2 is None:
            return None
        with self.map_lock:
            msg, ver = self.last_map_msg, self.map_version
        if msg is None:
            return None
        hub = self.hub
        if hub.map_png is not None and (hub.map_png_version == ver or
                                        time.monotonic() - getattr(self, '_map_enc_t', 0.0) < float(self.g('map_period_s'))):
            return hub.map_png
        w, h = msg.info.width, msg.info.height
        try:
            grid = np.frombuffer(msg.data, np.int8).reshape(h, w)
        except (TypeError, ValueError):
            grid = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        rgb = _LUT[grid.astype(np.int16) + 1][::-1]       # row 0 = top = largest y
        ok, buf = cv2.imencode('.png', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 3])
        if ok:
            hub.map_png, hub.map_png_version = buf.tobytes(), ver
            self._map_enc_t = time.monotonic()
        return hub.map_png

    # ------------------------------------------------------------ housekeeping (executor thread)
    def housekeeping(self) -> None:
        now = time.monotonic()
        hub = self.hub
        want = hub.viewers() > 0 or now - hub.last_client_activity < float(self.g('idle_unsubscribe_s'))
        if want and not self.heavy:
            self.heavy = [
                self.create_subscription(TFMessage, '/tf', self.on_tf, 50),
                self.create_subscription(Odometry, self.g('odom_topic'), self.on_odom, 5),
                self.create_subscription(OccupancyGrid, self.g('map_topic'), self.on_map, LATCHED),
            ]
            self.get_logger().info('viewer connected: subscribed to /tf, odometry and map')
        elif not want and self.heavy:
            for s in self.heavy:
                self.destroy_subscription(s)
            self.heavy = []
            self.get_logger().info('no viewers: dropped /tf, odometry and map subscriptions')
        for kind, topic in (('color', self.g('camera_topic')), ('depth', self.g('depth_topic'))):
            want_img = now < hub.img_wanted[kind]
            if want_img and self.img_subs[kind] is None:
                self.img_subs[kind] = self.create_subscription(
                    Image, topic, lambda m, k=kind: self.on_image(k, m), qos_profile_sensor_data)
            elif not want_img and self.img_subs[kind] is not None:
                self.destroy_subscription(self.img_subs[kind])
                self.img_subs[kind] = None
                hub.img_jpg[kind] = None
        hub.set('system', _read_proc())
        hub.set('lock', self.lock_state())

    # ------------------------------------------------------------ commands (HTTP threads)
    def lock_state(self) -> Dict[str, Any]:
        st = self.hub.snapshot()
        reasons = self.guard.lock_reasons(st.get('gate', 'UNKNOWN'), st.get('motors_enabled'),
                                          st['age'].get('/base_controller/motors_enabled', 1e9))
        return {'motion_allowed': not reasons, 'reasons': reasons}

    def handle_command(self, text: str) -> Dict[str, Any]:
        text = clean_text(text)
        if not text:
            return {'ok': False, 'reason': 'empty command'}
        now = time.monotonic()
        kind, moves = self.guard.classify(text)
        if kind != 'STOP' and len(self.cmd_times) >= 3 and now - self.cmd_times[-3] < 2.0:
            return {'ok': False, 'reason': 'too many commands, wait a moment'}
        if moves:
            lock = self.lock_state()
            if not lock['motion_allowed']:
                why = '; '.join(lock['reasons'])
                self.get_logger().warn(f'refused motion command {text!r}: {why}')
                self.hub.event('command', {'text': text, 'kind': kind, 'sent': False, 'reason': why})
                return {'ok': False, 'blocked': True, 'kind': kind,
                        'reason': f'Not sent: this command would move the robot and motion is locked ({why}).'}
        self.cmd_times.append(now)
        self.query_pub.publish(String(data=text))
        self.get_logger().info(f'operator command -> /user_query: {text!r} ({kind})')
        self.hub.event('command', {'text': text, 'kind': kind, 'sent': True})
        return {'ok': True, 'kind': kind}

    def handle_describe(self) -> Dict[str, Any]:
        now = time.monotonic()
        if now - self.last_describe < 3.0:
            return {'ok': False, 'reason': 'the VLM was asked less than 3 s ago'}
        self.last_describe = now
        self.trigger_pub.publish(Empty())
        return {'ok': True}


# ====================================================================== HTTP
def make_handler(node: WebConsole, hub: Hub, static_dir: str):
    pin = str(node.g('access_pin') or '')

    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'ScoutWeb/1.0'

        def log_message(self, fmt, *args):  # keep the console quiet
            pass

        def _send(self, code: int, body: bytes, ctype: str, extra: Optional[Dict[str, str]] = None) -> None:
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            if self.command != 'HEAD':
                self.wfile.write(body)

        def _json(self, code: int, obj: Any) -> None:
            self._send(code, json.dumps(obj).encode(), 'application/json')

        def do_GET(self):  # noqa: N802
            path = urlparse(self.path).path
            if path == '/events':
                return self._events()
            if path == '/map.png':
                png = node.map_png()
                return self._send(200, png, 'image/png') if png else self._send(204, b'', 'image/png')
            if path in ('/image/color.jpg', '/image/depth.jpg'):
                kind = path[7:12]
                hub.img_wanted[kind] = time.monotonic() + 5.0
                jpg = hub.img_jpg[kind]
                return self._send(200, jpg, 'image/jpeg') if jpg else self._send(204, b'', 'image/jpeg')
            if path == '/api/state':
                return self._json(200, hub.snapshot())
            if path == '/':
                path = '/index.html'
            full = os.path.realpath(os.path.join(static_dir, path.lstrip('/')))
            if not full.startswith(os.path.realpath(static_dir) + os.sep) or not os.path.isfile(full):
                return self._send(404, b'not found', 'text/plain')
            ctype = mimetypes.guess_type(full)[0] or 'application/octet-stream'
            with open(full, 'rb') as f:
                body = f.read()
            extra = {}
            if full.endswith('.gz') and 'vosk' in full:
                ctype = 'application/gzip'
            return self._send(200, body, ctype, extra)

        def do_HEAD(self):  # noqa: N802
            if urlparse(self.path).path.startswith(('/events', '/image/')):
                return self._send(200, b'', 'text/plain')
            return self.do_GET()

        def do_POST(self):  # noqa: N802
            path = urlparse(self.path).path
            if not node.panels and path != '/api/stop':   # stop is always accepted
                return self._json(403, {'ok': False, 'reason': 'commands go over the radio link; this page is view-only'})
            if pin and self.headers.get('X-Pin', '') != pin:
                return self._json(403, {'ok': False, 'reason': 'wrong or missing PIN'})
            n = min(int(self.headers.get('Content-Length', '0') or 0), 4096)
            try:
                data = json.loads(self.rfile.read(n) or b'{}')
            except Exception:
                data = {}
            if path == '/api/command':
                return self._json(200, node.handle_command(str(data.get('text', ''))))
            if path == '/api/stop':
                return self._json(200, node.handle_command('stop'))
            if path == '/api/describe':
                return self._json(200, node.handle_describe())
            return self._json(404, {'ok': False, 'reason': 'unknown endpoint'})

        def _events(self):
            if hub.viewers() >= 8:
                return self._send(503, b'too many viewers', 'text/plain')
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            cid, q = hub.add_client()
            try:
                self._sse('hello', {'history': hub.histories()})
                self._sse('state', hub.snapshot())
                next_state = time.monotonic() + 1.0
                while rclpy.ok():
                    timeout = max(0.05, next_state - time.monotonic())
                    try:
                        kind, data = q.get(timeout=timeout)
                        self._sse(kind, data)
                    except queue.Empty:
                        pass
                    if time.monotonic() >= next_state:
                        self._sse('state', hub.snapshot())
                        next_state = time.monotonic() + 1.0
            except (BrokenPipeError, ConnectionResetError, ssl.SSLError, OSError):
                pass
            finally:
                hub.drop_client(cid)

        def _sse(self, kind: str, data: Any) -> None:
            self.wfile.write(f'event: {kind}\ndata: {json.dumps(data, default=str)}\n\n'.encode())
            self.wfile.flush()

    return Handler


def find_static(node: WebConsole) -> str:
    d = node.g('static_dir')
    if d:
        return d
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('scout_web'), 'static')
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), 'static')


def serve(server: ThreadingHTTPServer) -> threading.Thread:
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    return t


def main(args=None) -> None:
    rclpy.init(args=args)
    hub = Hub()
    node = WebConsole(hub)
    static_dir = find_static(node)
    handler = make_handler(node, hub, static_dir)
    bind = node.g('bind')
    servers = []

    ThreadingHTTPServer.daemon_threads = True
    http = ThreadingHTTPServer((bind, int(node.g('http_port'))), handler)
    servers.append(http)
    serve(http)
    msg = f'web console on http://{bind}:{node.g("http_port")}'

    cert, key = node.g('cert_file'), node.g('key_file')
    if int(node.g('https_port')) > 0 and os.path.isfile(cert) and os.path.isfile(key):
        https = ThreadingHTTPServer((bind, int(node.g('https_port'))), handler)
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(cert, key)
        # handshake in the per-request thread, so a stalled client cannot block accept()
        https.socket = ctx.wrap_socket(https.socket, server_side=True, do_handshake_on_connect=False)
        servers.append(https)
        serve(https)
        msg += f' and https://{bind}:{node.g("https_port")} (voice needs https)'
    else:
        msg += f' (no certificate at {cert}: HTTPS off, so browser voice input is unavailable)'
    node.get_logger().info(msg + f'; static files from {static_dir}')

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for s in servers:
            s.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
