"""semantic_bridge: connects the real VLM node to the agent nodes.

The decision, query and alert nodes listen to /semantic_descriptions (custom_msgs/SemanticScene) and
ask for a re-scan on /trigger_detection (Bool). The VLM node on Scout speaks a different language:
it publishes /vlm/caption (String) and listens to /vlm/trigger (Empty). Without this bridge the
decision engine never sees an object and "what do you see?" never gets an answer.

    /vlm/caption  "caption=<text>; object=<class> box (x1,y1,x2,y2); distance_m=<m|unknown>; trigger=<why>"
        -> /semantic_descriptions  one SemanticObject: class, caption as description, distance,
                                   bearing (from the box centre and camera_info) and, when TF allows,
                                   its position in the agent's map_frame (has_position=True)
        "object=full image (no detections)" -> a scene with no objects and the caption as scene_summary
                                   (so a hazard word still raises a scene-level alert)
    /trigger_detection (Bool True) -> /vlm/trigger (Empty)   (arrival re-scan, "what do you see?")
    /memory/clear (Empty)          -> forget the object ids

Object ids follow the same rule as object_memory: the same class within merge_radius_m of a place
already seen is the same object (id kept), anything else is a new object. So "new vs. seen" is
decided by location, and the decision engine's visited list survives a class being seen again.
Read-only for motion.
"""
from __future__ import annotations

import math
import re
from typing import List, Optional, Tuple

try:  # ROS imports are optional so the pure helpers below can be unit-tested without ROS
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import Bool, Empty, String
    from tf2_ros import Buffer, TransformListener

    from . import tf_share
except ImportError:  # pragma: no cover
    rclpy = None
    Node = object

CAP_RE = re.compile(r"caption=(?P<text>.*?); object=(?P<obj>.*?); distance_m=(?P<d>[^;]*)")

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

BOX_RE = re.compile(r"^(?P<label>.+?) box \((?P<x1>-?\d+),(?P<y1>-?\d+),(?P<x2>-?\d+),(?P<y2>-?\d+)\)$")


def parse(s: str) -> Optional[dict]:
    """{'text', 'label' (None for a full-image caption), 'distance' (m or None), 'box'} or None."""
    m = CAP_RE.search(s or "")
    if not m:
        return None
    try:
        dist = float(m.group("d"))
        if not math.isfinite(dist) or dist <= 0.0:
            dist = None
    except ValueError:
        dist = None
    b = BOX_RE.match(m.group("obj").strip())
    if not b:
        return {"text": m.group("text").strip(), "label": None, "distance": None, "box": None}
    return {"text": m.group("text").strip(), "label": b.group("label").strip().lower(), "distance": dist,
            "box": tuple(int(b.group(k)) for k in ("x1", "y1", "x2", "y2"))}


def bearing(box: Tuple[int, int, int, int], fx: float, cx: float) -> float:
    """Angle of the box centre from the camera axis, LEFT positive (radians)."""
    u = 0.5 * (box[0] + box[2])
    return -math.atan2(u - cx, fx)


def camera_point(distance: float, brg: float) -> Tuple[float, float]:
    """Point in camera_link (x forward, y left); distance is depth along the axis, as the VLM measures it."""
    return distance, distance * math.tan(brg)


class IdTable:
    """Same class within radius of a known place -> same id; otherwise a new id."""

    def __init__(self, radius_m: float = 0.75) -> None:
        self.radius = radius_m
        self.items: List[Tuple[str, str, float, float]] = []  # (id, label, x, y)
        self.counter = 0

    def clear(self) -> None:
        self.items.clear()

    def resolve(self, label: str, xy: Optional[Tuple[float, float]]) -> str:
        if xy is None:
            return f"{label}:unplaced"   # repeats of an unplaceable class are not new objects
        best = None
        for i, (oid, lab, x, y) in enumerate(self.items):
            d = math.hypot(x - xy[0], y - xy[1])
            if lab == label and d <= self.radius and (best is None or d < best[0]):
                best = (d, i)
        if best is not None:
            oid, lab, x, y = self.items[best[1]]
            self.items[best[1]] = (oid, lab, 0.5 * (x + xy[0]), 0.5 * (y + xy[1]))
            return oid
        self.counter += 1
        oid = f"{label}-{self.counter}"
        self.items.append((oid, label, xy[0], xy[1]))
        return oid


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SemanticBridge(Node):
    def __init__(self, **kw) -> None:
        super().__init__("semantic_bridge", **kw)
        p = self.declare_parameter
        p("map_frame", "odom")          # the agent nodes' goal frame (same as agent_system.launch map_frame)
        p("camera_frame", "camera_link")
        p("merge_radius_m", 0.75)       # same as object_memory / the VLM's known_radius
        p("caption_topic", "/vlm/caption")
        p("camera_info_topic", "/camera/color/camera_info")
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        from custom_msgs.msg import SemanticObject, SemanticScene
        self.SemanticObject, self.SemanticScene = SemanticObject, SemanticScene
        self.ids = IdTable(float(g("merge_radius_m")))
        self.K: Optional[Tuple[float, float]] = None
        self.tf = tf_share.buffer(self)
        self.scene_pub = self.create_publisher(SemanticScene, "/semantic_descriptions", 10)
        self.vlm_trigger_pub = self.create_publisher(Empty, "/vlm/trigger", 10)
        self.create_subscription(String, str(g("caption_topic")), self.on_caption, 10)
        self.create_subscription(CameraInfo, str(g("camera_info_topic")), self.on_info, qos_profile_sensor_data)
        self.create_subscription(Bool, "/trigger_detection", self.on_trigger, 10)
        self.create_subscription(Empty, "/memory/clear", lambda _m: self.ids.clear(), 10)
        self.get_logger().info("semantic_bridge ready: /vlm/caption -> /semantic_descriptions, "
                               "/trigger_detection -> /vlm/trigger")

    def on_info(self, m) -> None:
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[2])

    def on_trigger(self, m) -> None:
        if m.data:
            self.vlm_trigger_pub.publish(Empty())

    def to_frame(self, lx: float, ly: float, raw: str = "") -> Optional[Tuple[float, float]]:
        try:
            t = lookup_at(self.tf, str(self.g("map_frame")), str(self.g("camera_frame")), raw)
        except Exception:  # noqa: BLE001
            return None
        tr, yaw = t.transform.translation, _yaw(t.transform.rotation)
        return tr.x + math.cos(yaw) * lx - math.sin(yaw) * ly, tr.y + math.sin(yaw) * lx + math.cos(yaw) * ly

    def on_caption(self, m) -> None:
        c = parse(m.data)
        if c is None:
            return
        scene = self.SemanticScene()
        scene.header.stamp = self.get_clock().now().to_msg()
        scene.header.frame_id = str(self.g("map_frame"))
        if c["label"] is None:
            scene.scene_summary = c["text"]
            self.scene_pub.publish(scene)
            return
        o = self.SemanticObject()
        o.class_label = c["label"]
        o.description = c["text"]
        o.confidence = float("nan")   # the caption line does not carry YOLO's confidence
        o.distance_m = float(c["distance"]) if c["distance"] is not None else float("nan")
        o.bearing_rad = float("nan")
        xy = None
        if self.K is not None:
            brg = bearing(c["box"], *self.K)
            o.bearing_rad = brg
            if c["distance"] is not None:
                xy = self.to_frame(*camera_point(c["distance"], brg), raw=m.data)
        if xy is not None:
            o.position.x, o.position.y = float(xy[0]), float(xy[1])
            o.has_position = True
        o.object_id = self.ids.resolve(c["label"], xy)
        scene.objects = [o]
        self.scene_pub.publish(scene)
        where = f" at ({xy[0]:.2f}, {xy[1]:.2f}) {self.g('map_frame')}" if xy else " (not placed)"
        self.get_logger().info(f"scene: {o.object_id}{where}: {c['text']}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SemanticBridge()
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
