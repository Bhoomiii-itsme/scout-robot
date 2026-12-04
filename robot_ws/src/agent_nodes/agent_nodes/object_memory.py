"""object_memory: remembers WHAT the VLM saw and WHERE, and keeps it across restarts.

Subscribes: /vlm/caption (String, "caption=<text>; object=<class> box (x1,y1,x2,y2); distance_m=<m|unknown>; trigger=<why>"),
            /camera/color/camera_info (to turn the box centre into a bearing), /memory/clear (Empty), TF.
Publishes:  /memory/objects (String, JSON list, latched), /user_response (only when the memory is cleared).
Saves:      memory_file (JSON), so the list survives reboots. Read-only for motion.

Each caption with a detected object and a distance becomes a position in map_frame (falls back to
fallback_frame when map is not available). The same class seen again within merge_radius_m updates the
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


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ObjectMemoryNode(Node):
    def __init__(self) -> None:
        super().__init__("object_memory")
        p = self.declare_parameter
        p("memory_file", "/workspace/debug/state/object_memory.json")
        p("map_frame", "map")
        p("fallback_frame", "odom")
        p("camera_frame", "camera_link")
        p("merge_radius_m", 0.75)
        p("max_objects", 5000)          # everything is kept until "Clear memory" (safety cap only)
        self.g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.objects: List[Dict[str, Any]] = self.load()
        self.K: Optional[Tuple[float, float]] = None   # (fx, cx)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(String, "/memory/objects", LATCHED)
        self.reply = self.create_publisher(String, "/user_response", 10)
        self.create_subscription(String, "/vlm/caption", self.on_caption, 10)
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
        for frame in (str(self.g("map_frame")), str(self.g("fallback_frame"))):
            try:
                t = lookup_at(self.tf, frame, str(self.g("camera_frame")), c.get("raw", ""))
            except Exception:  # noqa: BLE001
                continue
            tr, yaw = t.transform.translation, yaw_of(t.transform.rotation)
            return frame, tr.x + math.cos(yaw) * lx - math.sin(yaw) * ly, tr.y + math.sin(yaw) * lx + math.cos(yaw) * ly
        return None

    def on_caption(self, m: String) -> None:
        c = parse_caption(m.data)
        if c is None:
            return
        where = self.locate(c)
        now = time.time()
        if where is None:
            self.get_logger().info(f"saw {c['label']} but cannot place it (no distance or transform)",
                                   throttle_duration_sec=30.0)
            return
        frame, x, y = where
        r = float(self.g("merge_radius_m"))
        same = [o for o in self.objects if o["label"] == c["label"] and o["frame"] == frame
                and math.hypot(o["x"] - x, o["y"] - y) <= r]
        if same:
            o = min(same, key=lambda o: math.hypot(o["x"] - x, o["y"] - y))
            n = o["count"]
            o["x"], o["y"] = round((o["x"] * n + x) / (n + 1), 3), round((o["y"] * n + y) / (n + 1), 3)
            o["count"], o["last_seen"], o["caption"] = n + 1, now, c["text"]
        else:
            self.objects.append({"id": int(now * 1000) % 10**9, "label": c["label"], "frame": frame,
                                 "x": round(x, 3), "y": round(y, 3), "count": 1, "first_seen": now,
                                 "last_seen": now, "caption": c["text"]})
            self.objects.sort(key=lambda o: o["last_seen"])
            self.objects = self.objects[-int(self.g("max_objects")):]
            self.get_logger().info(f"new object in memory: {c['label']} at ({x:.2f}, {y:.2f}) {frame}")
        self.save()
        self.publish()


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
