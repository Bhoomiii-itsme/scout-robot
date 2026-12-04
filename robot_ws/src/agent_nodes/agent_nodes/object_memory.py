"""object_memory: remembers WHAT the VLM saw and WHERE, and keeps it across restarts.

Subscribes: /vlm/caption (String, "caption=<text>; object=<class> box (x1,y1,x2,y2); distance_m=<m|unknown>; trigger=<why>"),
            /vlm/new_objects (String JSON: every NEW object the VLM placed in one check, not only the captioned one),
            /camera/color/camera_info (to turn the box centre into a bearing), /memory/clear (Empty), TF.
Publishes:  /memory/objects (String, JSON list, latched), /user_response (only when the memory is cleared).
Saves:      memory_file (JSON), so the list survives reboots. Read-only for motion.

Each detected object with a distance becomes a position in map_frame. Nothing is stored while the map
frame is missing (no odom fallback since 4 Dec 2026: odom restarts with every stack start, so odom
positions never matched again). The same class seen again within same_radius() (merge_radius_m for small
things, up to 1.5-2 m for big ones like a bed, whose box centre moves with the viewpoint) updates the
existing entry (count, last time, caption) instead of adding a new one.
"""
from __future__ import annotations

import json
import math
import os
import re
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from . import tf_share

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CAP_RE = re.compile(r"caption=(?P<text>.*?); object=(?P<obj>.*?); distance_m=(?P<d>[^;]*)")
BOX_RE = re.compile(r"^(?P<label>.+?) box \((?P<x1>-?\d+),(?P<y1>-?\d+),(?P<x2>-?\d+),(?P<y2>-?\d+)\)$")

STAMP_RE = re.compile(r"; stamp=(?P<s>\d+\.\d+)")


def lookup_at(tf, target: str, source: str, text: str):
    """Transform at the caption's camera-frame time (the VLM answers seconds later, the robot may have
    turned meanwhile); falls back to the latest transform (old captions or no stamp)."""
    m = STAMP_RE.search(text or "")
    if m:
        try:
            return tf.lookup_transform(target, source, Time(nanoseconds=int(round(float(m.group("s")) * 1e9))))
        except Exception:  # noqa: BLE001  (extrapolation / buffer too short)
            pass
    return tf.lookup_transform(target, source, Time())


def parse_caption(s: str) -> Optional[Dict[str, Any]]:
    m = CAP_RE.search(s or "")
    if not m:
        return None
    b = BOX_RE.match(m.group("obj").strip())
    if not b:
        return None                      # "full image (no detections)": nothing to place
    try:
        dist = float(m.group("d"))
    except ValueError:
        dist = None
    return {"text": m.group("text").strip(), "label": b.group("label").strip().lower(), "distance": dist,
            "box": tuple(int(b.group(k)) for k in ("x1", "y1", "x2", "y2")), "raw": s}


# Must match same_radius() in vlm/python_files/smolvlm_kd_ros_node.py.
BIG_RADIUS = {"bed": 1.5, "couch": 1.5, "sofa": 1.5, "dining table": 1.2, "refrigerator": 1.0, "tv": 1.0,
              "bench": 1.2, "toilet": 0.9, "oven": 0.9, "sink": 0.9}


def same_radius(label: str, base: float, width_m: Optional[float] = None,
                other_width_m: Optional[float] = None) -> float:
    """Distance within which a detection of `label` is the SAME object as a remembered one (m, <= 2.0)."""
    w = max([v for v in (width_m, other_width_m) if v] or [0.0])
    return min(2.0, max(base, BIG_RADIUS.get(label.lower(), 0.0), 0.5 * w + 0.4))


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ObjectMemoryNode(Node):
    def __init__(self, **kw) -> None:
        super().__init__("object_memory", **kw)
        p = self.declare_parameter
        p("memory_file", "/workspace/debug/state/object_memory.json")
        p("map_frame", "map")
        p("fallback_frame", "")         # "" = none: never store in odom (it restarts with every stack start)
        p("camera_frame", "camera_link")
        p("merge_radius_m", 0.75)
        p("max_objects", 5000)          # everything is kept until "Clear memory" (safety cap only)
        self.g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.objects: List[Dict[str, Any]] = self.load()
        self.K: Optional[Tuple[float, float]] = None   # (fx, cx)
        self.tf = tf_share.buffer(self)
        self.pub = self.create_publisher(String, "/memory/objects", LATCHED)
        self.reply = self.create_publisher(String, "/user_response", 10)
        self.create_subscription(String, "/vlm/caption", self.on_caption, 10)
        self.create_subscription(String, "/vlm/new_objects", self.on_new_objects, 10)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Empty, "/memory/clear", self.on_clear, 10)
        self.publish()
        self.get_logger().info(f"object_memory ready: {len(self.objects)} object(s) from {self.g('memory_file')}")

    # ------------------------------------------------------------------ storage
    def load(self) -> List[Dict[str, Any]]:
        try:
            with open(str(self.g("memory_file"))) as f:
                data = json.load(f)
            if not isinstance(data, list):
                return []
            return sorted(data, key=lambda o: o.get("last_seen", 0))[-int(self.g("max_objects")):]
        except (OSError, ValueError):
            return []

    def save(self) -> None:
        path = str(self.g("memory_file"))
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path + ".tmp", "w") as f:
                json.dump(self.objects, f, indent=1)
            os.replace(path + ".tmp", path)
        except OSError as exc:
            self.get_logger().error(f"could not save {path}: {exc}", throttle_duration_sec=30.0)

    def publish(self) -> None:
        self.pub.publish(String(data=json.dumps(self.objects)))

    # ------------------------------------------------------------------ callbacks
    def on_info(self, m: CameraInfo) -> None:
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[2])

    def on_clear(self, _m) -> None:
        n = len(self.objects)
        self.objects = []
        self.save()
        self.publish()
        self.get_logger().warn(f"memory cleared by the operator ({n} object(s) forgotten)")
        self.reply.publish(String(data=f"Memory cleared: I forgot {n} object{'s' if n != 1 else ''}."))

    def locate(self, c: Dict[str, Any]) -> Optional[Tuple[str, float, float]]:
        d = c["distance"]
        if d is None or not math.isfinite(d) or d <= 0 or self.K is None:
            return None
        fx, cx = self.K
        u = 0.5 * (c["box"][0] + c["box"][2])
        lx, ly = d, -(u - cx) * d / fx                 # camera_link: x forward, y left (d = depth along the axis)
        for frame in [f for f in (str(self.g("map_frame")), str(self.g("fallback_frame"))) if f]:
            try:
                t = lookup_at(self.tf, frame, str(self.g("camera_frame")), c.get("raw", ""))
            except Exception:  # noqa: BLE001
                continue
            tr, yaw = t.transform.translation, yaw_of(t.transform.rotation)
            return frame, tr.x + math.cos(yaw) * lx - math.sin(yaw) * ly, tr.y + math.sin(yaw) * lx + math.cos(yaw) * ly
        return None

    def on_caption(self, m: String) -> None:
        c = parse_caption(m.data)
        if c is not None and self.remember(c):
            self.save()
            self.publish()

    def on_new_objects(self, m: String) -> None:
        """Every new object of one VLM check (the caption names only one of them)."""
        try:
            data = json.loads(m.data)
            stamp = str(data.get("stamp", ""))
            items = list(data.get("objects", []))
        except (ValueError, AttributeError, TypeError):
            return
        changed = False
        for it in items:
            try:
                c = {"text": "", "label": str(it["label"]).strip().lower(), "distance": float(it["distance"]),
                     "box": tuple(int(v) for v in it["box"]), "raw": f"; stamp={stamp}" if stamp else ""}
            except (KeyError, TypeError, ValueError):
                continue
            changed = self.remember(c) or changed
        if changed:
            self.save()
            self.publish()

    def remember(self, c: Dict[str, Any]) -> bool:
        """Add or merge one placed object. False when it cannot be placed (no distance or no map frame)."""
        where = self.locate(c)
        now = time.time()
        if where is None:
            self.get_logger().info(f"saw {c['label']} but cannot place it (no distance, or no map frame yet)",
                                   throttle_duration_sec=30.0)
            return False
        frame, x, y = where
        width = None
        if self.K is not None and c.get("distance"):
            width = round((c["box"][2] - c["box"][0]) * c["distance"] / self.K[0], 3)
        base = float(self.g("merge_radius_m"))
        same = [o for o in self.objects if o["label"] == c["label"] and o["frame"] == frame
                and math.hypot(o["x"] - x, o["y"] - y) <= same_radius(c["label"], base, width, o.get("width_m"))]
        if same:
            o = min(same, key=lambda o: math.hypot(o["x"] - x, o["y"] - y))
            n = o["count"]
            o["x"], o["y"] = round((o["x"] * n + x) / (n + 1), 3), round((o["y"] * n + y) / (n + 1), 3)
            o["count"], o["last_seen"] = n + 1, now
            if c["text"]:
                o["caption"] = c["text"]
            if width and width > o.get("width_m", 0.0):
                o["width_m"] = width
        else:
            self.objects.append({"id": int(now * 1000) % 10**9, "label": c["label"], "frame": frame,
                                 "x": round(x, 3), "y": round(y, 3), "count": 1, "first_seen": now,
                                 "last_seen": now, "caption": c["text"], "width_m": width or 0.0})
            self.objects.sort(key=lambda o: o["last_seen"])
            self.objects = self.objects[-int(self.g("max_objects")):]
            self.get_logger().info(f"new object in memory: {c['label']} at ({x:.2f}, {y:.2f}) {frame}")
        return True


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectMemoryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
