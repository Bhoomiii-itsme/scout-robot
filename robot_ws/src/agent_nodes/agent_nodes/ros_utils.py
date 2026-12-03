"""Shared ROS2 <-> engine conversions used by decision, action, query and alert nodes.

ADAPT: field names of custom_msgs are assumed from the spec. Change them here
once and all nodes follow.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from tf2_ros import Buffer, TransformException

from .decision_engine import Pose2D, SemanticObject, SemanticScene


def finite(value, positive_only: bool = False) -> Optional[float]:
    """float(value) or None if missing / NaN / inf (/ <= 0 when positive_only)."""
    if value is None:
        return None
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v) or (positive_only and v <= 0.0):
        return None
    return v


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def robot_pose_from_tf(
    tf_buffer: Buffer, map_frame: str, base_frame: str, logger=None
) -> Optional[Pose2D]:
    """Robot pose in the MAP frame (None until the transform exists)."""
    try:
        t = tf_buffer.lookup_transform(map_frame, base_frame, Time())
    except TransformException as exc:
        if logger is not None:
            logger.warn(
                f"no {map_frame}->{base_frame} transform yet: {exc}", throttle_duration_sec=5.0
            )
        return None
    tr = t.transform.translation
    return Pose2D(tr.x, tr.y, yaw_from_quaternion(t.transform.rotation))


def pose2d_to_stamped(pose: Pose2D, frame_id: str, stamp) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.pose.position.x = float(pose.x)
    msg.pose.position.y = float(pose.y)
    msg.pose.orientation.z = math.sin(pose.yaw / 2.0)
    msg.pose.orientation.w = math.cos(pose.yaw / 2.0)
    return msg


def stamped_to_pose2d(msg) -> Optional[Pose2D]:
    """Accepts PoseStamped or Pose. Returns None if the pose was never set.

    FIX: an unset PoseStamped (frame_id "" and an all-zero quaternion) used to
    come back as Pose2D(0, 0, 0), which the decision engine then used as the
    robot's real position when replanning.
    """
    if msg is None:
        return None
    header = getattr(msg, "header", None)
    if header is not None and not header.frame_id:
        return None
    p = getattr(msg, "pose", msg)
    q = p.orientation
    if q.x == 0.0 and q.y == 0.0 and q.z == 0.0 and q.w == 0.0:
        return None  # never filled in
    return Pose2D(p.position.x, p.position.y, yaw_from_quaternion(q))


def position_from_msg(o) -> Optional[Tuple[float, float, float]]:
    """ADAPT: optional `position` (geometry_msgs/Point) + `has_position` (bool)."""
    pos = getattr(o, "position", None)
    if pos is None:
        return None
    x, y, z = finite(pos.x), finite(pos.y), finite(pos.z)
    if x is None or y is None:
        return None
    has = getattr(o, "has_position", None)
    if has is not None and not has:
        return None
    if has is None and x == 0.0 and y == 0.0 and (z or 0.0) == 0.0:
        return None  # (0,0,0) with no flag means "not set"
    return (x, y, z or 0.0)


def scene_from_msg(msg) -> SemanticScene:
    """ADAPT: field names of custom_msgs/SemanticScene and its objects."""
    objects = []
    for o in msg.objects:
        objects.append(
            SemanticObject(
                object_id=str(o.object_id),
                class_label=str(o.class_label),
                confidence=finite(getattr(o, "confidence", None)),
                distance_m=finite(getattr(o, "distance_m", None), positive_only=True),
                description=str(getattr(o, "description", "")),
                scene_summary=str(getattr(o, "scene_summary", "")),
                position=position_from_msg(o),
                bearing_rad=finite(getattr(o, "bearing_rad", None)),
            )
        )
    return SemanticScene(objects=objects, scene_summary=str(getattr(msg, "scene_summary", "")))
