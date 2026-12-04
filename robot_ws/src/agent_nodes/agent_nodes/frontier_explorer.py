#!/usr/bin/env python3
"""Frontier explorer: drives Scout to the edge of the known map, one goal at a time, while the operator allows it.

    /map (RTAB-Map OccupancyGrid) -> frontiers (free cells next to unknown) -> clusters -> best goal
    -> /explore/navigate_to_pose (goal_mux, lowest priority) -> Nav2 -> cmd_vel_gate -> base (locks)

Runs only while /explore/approved is True (set by radio_link when the operator says yes to
"Start exploring" or "Continue": that only releases the brakes) AND the agent mode is AUTONOMOUS_AGENT
(require_autonomous). Losing either (STOP, "not yet", lost link, human mode) cancels the goal at once.
Nothing here bypasses a lock: goal_mux rejects explore goals without approval, cmd_vel_gate and
base_controller still need the operator's release, and the safety monitor can stop everything.

Goal choice: clusters of >= min_frontier_cells cells; score = size / (1 + distance). A goal that fails or
times out is blacklisted (blacklist_radius_m) so the robot does not try the same spot forever.
When no frontier is left it keeps ROAMING: a random free spot roam_min_m..roam_max_m away, clear of walls
and away from recent goals, so Scout keeps moving (Nav2 avoids obstacles) until stopped. The decision
engine's goals (goal_mux priority 2) override these (priority 1).

Recovery (4 Dec 2026): in autonomous mode, a floor drop / obstacle safety stop, or a goal Nav2 gives up on
(wall in the way), cancels the goal, marks the spot ahead as no-go, BACKS UP (recover_back_s at
recover_speed, which cmd_vel_gate lets through even during a safety stop), then turns 90 degrees towards
the side with more unexplored edge cells (left or right; 50/50 when equal) and explores on from there.

Hazards (added 4 Dec 2026): a CRITICAL alert from the decision engine (/agent_decisions) cancels the
explore goal and pauses exploring for hazard_pause_s; every hazard with a known place (CRITICAL or
WARNING) becomes a keep-out circle (hazard_keepout_m) that frontier and roam goals avoid until the map
or the memory is reset.
"""
from __future__ import annotations

import math
import random
import threading
import time
from collections import deque
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.srv import GetMap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, String
try:
    from custom_msgs.msg import AgentDecision as AgentDecisionMsg
except ImportError:  # pragma: no cover
    AgentDecisionMsg = None
from tf2_ros import Buffer, TransformException, TransformListener

from . import tf_share

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def find_frontiers(grid: np.ndarray, free_max: int = 25) -> np.ndarray:
    """Boolean mask: free cells with at least one unknown 4-neighbour."""
    free = (grid >= 0) & (grid <= free_max)
    unk = grid < 0
    nb = np.zeros_like(unk)
    nb[1:, :] |= unk[:-1, :]
    nb[:-1, :] |= unk[1:, :]
    nb[:, 1:] |= unk[:, :-1]
    nb[:, :-1] |= unk[:, 1:]
    return free & nb


def clusters(mask: np.ndarray) -> List[List[Tuple[int, int]]]:
    """8-connected clusters of True cells, as lists of (row, col)."""
    seen = np.zeros_like(mask)
    out = []
    rows, cols = mask.shape
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        q = deque([(r0, c0)])
        seen[r0, c0] = True
        cl = []
        while q:
            r, c = q.popleft()
            cl.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < rows and 0 <= cc < cols and mask[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        q.append((rr, cc))
        out.append(cl)
    return out


def frontier_score(size: int, dist_m: float, turn_rad: float, turn_weight_m: float) -> float:
    """Bigger and nearer frontiers win; a goal off to the side or behind costs its turn as extra distance
    (turn_weight_m metres per radian), so Scout prefers to keep going instead of turning round (5 Dec 2026)."""
    return size / (1.0 + dist_m + turn_weight_m * abs(turn_rad))


def heading_to(x0: float, y0: float, yaw0: float, x: float, y: float) -> float:
    """Signed turn (rad, -pi..pi) from heading yaw0 at (x0, y0) to face (x, y)."""
    return math.atan2(math.sin(math.atan2(y - y0, x - x0) - yaw0), math.cos(math.atan2(y - y0, x - x0) - yaw0))


def clear_of_walls(grid: np.ndarray, r: int, c: int, cells: int) -> bool:
    r0, r1 = max(0, r - cells), min(grid.shape[0], r + cells + 1)
    c0, c1 = max(0, c - cells), min(grid.shape[1], c + cells + 1)
    return not np.any(grid[r0:r1, c0:c1] >= 65)


class FrontierExplorer(Node):
    def __init__(self, **kw) -> None:
        super().__init__("frontier_explorer", **kw)
        p = self.declare_parameter
        p("map_topic", "/map")
        p("map_frame", "map")              # frame of /map
        p("goal_frame", "odom")            # Nav2's global frame (nav2_scout mode:=odom -> odom)
        p("base_frame", "base_link")
        p("min_frontier_cells", 8)
        p("wall_clearance_m", 0.25)        # goal cell must have no wall this close
        p("min_goal_dist_m", 0.4)
        p("goal_timeout_s", 90.0)
        p("blacklist_radius_m", 0.5)
        p("period_s", 2.0)
        p("finish_after_s", 40.0)          # "finished" only after no frontier for this long ...
        p("min_known_cells", 300)
        p("require_autonomous", True)      # drive only in AUTONOMOUS_AGENT mode (human mode: no self-driving)
        p("roam", True)                    # no frontier left: keep moving to random free spots
        p("roam_min_m", 0.8)
        p("wander", True)                  # no frontier and no free cell to roam to (bad / tiny map): drive
        p("wander_m", 1.0)                 # this far ahead (or turned), Nav2's live costmap avoids obstacles
        p("recover", True)                 # back up + turn towards unexplored space on a drop / wall
        p("recover_back_s", 2.0)
        p("recover_speed", 0.12)
        p("recover_turn_speed", 0.7)
        p("recover_cooldown_s", 6.0)
        p("release_silence_s", 4.0)        # /motion/release silent this long = treat as locked (pause exploring)
        p("blind_recover_s", 2.0)          # camera blind (no depth) this long -> back up + turn
        p("turn_weight_m", 0.5)            # frontier choice: 1 rad of turning counts like 0.5 m more distance
        p("sensor_stop_grace_s", 3.0)       # goal ended this soon after a camera/odom dropout: retry, no recovery
        p("recover_max", 4)                # this many recoveries in a row without progress -> pause and say so
        p("cmd_topic", "/cmd_vel_recovery")   # cmd_vel_gate extra input (back-up / turn, no Nav2 goal)
        p("hazard_pause_s", 15.0)          # CRITICAL alert: stop exploring this long
        p("hazard_keepout_m", 1.5)         # no explore/roam goal this close to a remembered hazard
        p("roam_max_m", 3.0)          # ... in a map with at least this many known cells (fresh map: wait)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.approved = False
        self.map: Optional[OccupancyGrid] = None
        self.blacklist: List[Tuple[float, float]] = []
        self.goal_handle = None
        self.goal_xy = None
        self.goal_xy_map = None
        self.goal_t = 0.0
        self.busy = False
        self.finished_told = False
        self.empty_told = False
        self.nogoal_since = None
        self.lock = threading.Lock()
        self.tf = tf_share.buffer(self)
        self.client = ActionClient(self, NavigateToPose, "/explore/navigate_to_pose")
        self.reply = self.create_publisher(String, "/user_response", 10)
        self.state_pub = self.create_publisher(String, "/explore/status", LATCHED)
        self.create_subscription(String, "/goal_mux/preempted", self.on_preempted, 10)
        self.create_subscription(OccupancyGrid, g("map_topic"), self.on_map, LATCHED)
        # RTAB-Map publishes /map only when the map changes (robot moving), so a standing robot may never
        # send one: ask for it with /rtabmap/get_map when it is missing or old.
        self.map_t = 0.0
        self.map_cli = self.create_client(GetMap, "/rtabmap/get_map")
        self.map_call = None
        self.released = False
        self.autonomous = not bool(g("require_autonomous"))
        self.recent: deque = deque(maxlen=6)          # recent goals (map frame): roam somewhere else
        self.create_subscription(Bool, "/explore/approved", self.on_approved, LATCHED)
        self.create_subscription(String, "/agent_mode", self.on_mode, 10)
        # the real brakes: radio_link's /motion/release (False while the master lock is on, after STOP, or
        # when the operator link is lost). No release (or silence > 1.5 s) = no exploring, no recovery moves.
        self.motion_ok, self.motion_t = False, 0.0
        self.create_subscription(Bool, "/motion/release", self.on_motion_release, 10)
        self.create_timer(0.5, self.check_motion_release)
        self.create_subscription(Empty, "/map_reset", self.on_map_reset, 10)
        self.safety = "UNKNOWN"
        self.blind_since: Optional[float] = None   # when "camera blind" began (None = not blind)
        self.odom_yaw: Optional[float] = None
        self.odom_t = 0.0
        self.rec = None                 # recovery state: dict(phase, t0, side, turned, last_yaw)
        self.rec_done_t = 0.0
        self.rec_count = 0
        self.cmd_pub = self.create_publisher(Twist, str(g("cmd_topic")), 10)
        self.sensor_stop_t = -1e9       # last time safety stopped for a sensor dropout (camera blind / no odom)
        self.preempted_t = -1e9         # last time goal_mux replaced our goal with a higher-priority one
        self.create_subscription(String, "/safety/status", self.on_safety, LATCHED)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 10)
        self.create_timer(0.1, self.recover_tick)
        self.hazards: List[Tuple[float, float]] = []   # map frame
        self.paused_until = 0.0
        if AgentDecisionMsg is not None:
            self.create_subscription(AgentDecisionMsg, "/agent_decisions", self.on_decision, 10)
        self.create_subscription(Empty, "/memory/clear", lambda _m: self.hazards.clear(), 10)
        self.create_timer(float(g("period_s")), self.tick)
        self.set_state("idle: waiting for the operator")
        self.get_logger().info("frontier_explorer ready (runs only while /explore/approved is True)")

    def set_state(self, s: str) -> None:
        self.state_pub.publish(String(data=s))

    def on_map(self, msg: OccupancyGrid) -> None:
        self.map, self.map_t = msg, time.monotonic()

    def on_map_reset(self, _msg) -> None:
        self.get_logger().info("map reset: forgetting the old map, explored edges and failed goals")
        self.cancel()
        self.map, self.map_t = None, 0.0
        self.blacklist.clear()
        self.hazards.clear()
        self.finished_told = self.empty_told = False
        self.nogoal_since = None
        if self.approved:
            self.set_state("exploring (new map)")

    def on_decision(self, msg) -> None:
        if str(msg.decision_type).upper() != "ALERT" or str(msg.reason).startswith("gave up"):
            return
        tp = msg.target_pose
        if tp.header.frame_id:      # hazard location: remember it in the /map frame
            src, dst = tp.header.frame_id, (self.map.header.frame_id if self.map else None) or self.g("map_frame")
            xy = (tp.pose.position.x, tp.pose.position.y)
            if src != dst:
                try:
                    t = self.tf.lookup_transform(dst, src, Time())
                    q = t.transform.rotation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    c, s = math.cos(yaw), math.sin(yaw)
                    xy = (t.transform.translation.x + c * xy[0] - s * xy[1],
                          t.transform.translation.y + s * xy[0] + c * xy[1])
                except TransformException:
                    xy = None
            if xy is not None and not self.near_hazard(*xy, radius=0.3):
                self.hazards.append(xy)
                self.get_logger().warn(f"hazard remembered at ({xy[0]:.2f}, {xy[1]:.2f}): explore goals keep away")
        if str(msg.alert_level).upper() == "CRITICAL":
            self.paused_until = time.monotonic() + float(self.g("hazard_pause_s"))
            with self.lock:
                active = self.goal_handle is not None
            if active:
                self.get_logger().warn(f"CRITICAL alert ({msg.reason}): cancelling the explore goal")
                self.cancel()
            if self.approved:
                self.set_state(f"paused {float(self.g('hazard_pause_s')):.0f} s: hazard ({msg.reason})")

    def near_hazard(self, x: float, y: float, radius: Optional[float] = None) -> bool:
        r = float(self.g("hazard_keepout_m")) if radius is None else radius
        return any(math.hypot(x - hx, y - hy) < r for hx, hy in self.hazards)

    def refresh_map(self) -> None:
        if time.monotonic() - self.map_t < 10.0 or self.map_call is not None or not self.map_cli.service_is_ready():
            return
        self.map_call = self.map_cli.call_async(GetMap.Request())

        def done(f):
            self.map_call = None
            try:
                m = f.result().map
                if m.info.width > 0:
                    self.on_map(m)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"get_map failed: {exc}", throttle_duration_sec=30.0)
        self.map_call.add_done_callback(done)

    def on_mode(self, msg: String) -> None:
        if not bool(self.g("require_autonomous")):
            return
        auto = msg.data.strip().upper().startswith("AUTONOMOUS")
        if auto != self.autonomous:
            self.autonomous = auto
            self.update_active("autonomous mode" if auto else "human monitoring mode")

    def on_approved(self, msg: Bool) -> None:
        self.released = bool(msg.data)
        self.update_active("operator " + ("released the brakes" if self.released else "stopped"))

    def on_motion_release(self, msg: Bool) -> None:
        self.motion_t = time.monotonic()
        if bool(msg.data) != self.motion_ok:
            self.motion_ok = bool(msg.data)
            self.update_active("motors " + ("released" if self.motion_ok else "locked"))

    def check_motion_release(self) -> None:
        # Silence only (an explicit False still pauses at once in on_motion_release). 1.5 s was too tight: the
        # release comes at 2 Hz and, at load 15-20, arrived late often enough to cancel a goal right after it
        # was sent (5 Dec 2026). Motion itself is still guarded by cmd_vel_gate and base_controller.
        if self.motion_ok and time.monotonic() - self.motion_t > float(self.g("release_silence_s")):
            self.motion_ok = False
            self.update_active("motion release silent")

    def update_active(self, why: str) -> None:
        was, self.approved = self.approved, self.released and self.autonomous and self.motion_ok
        if not self.approved:
            self.set_state("waiting: " + ("brakes on" if not self.released else "switch to autonomous mode"
                                          if not self.autonomous else "motors locked (master lock or STOP)"))
        if was and not self.approved:
            self.get_logger().info(f"exploring paused ({why}): cancelling the goal")
            self.cancel()
        elif self.approved and not was:
            self.finished_told = self.empty_told = False
            self.nogoal_since = None
            self.blacklist.clear()
            self.get_logger().info(f"exploring started ({why})")
            self.set_state("exploring")

    def cancel(self) -> None:
        with self.lock:
            h, self.goal_handle, self.goal_xy = self.goal_handle, None, None
        if h is not None:
            h.cancel_goal_async()

    # ------------------------------------------------------------------ goal choice
    # ------------------------------------------------------------------ recovery (drop / wall)
    def on_odom(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        self.odom_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_t = time.monotonic()

    def robot_pose(self, frame: str) -> Optional[Tuple[float, float, float]]:
        try:
            t = self.tf.lookup_transform(frame, self.g("base_frame"), Time())
        except TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def pick_side(self) -> str:
        """'left' or 'right': the side with more unexplored edge (frontier) cells within 2.5 m; 50/50 on a tie."""
        m = self.map
        left = right = 0
        pose = self.robot_pose(m.header.frame_id or self.g("map_frame")) if m is not None else None
        if pose is not None:
            i = m.info
            grid = np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width)
            rows, cols = np.nonzero(find_frontiers(grid))
            xs = i.origin.position.x + (cols + 0.5) * i.resolution - pose[0]
            ys = i.origin.position.y + (rows + 0.5) * i.resolution - pose[1]
            near = np.hypot(xs, ys) <= 2.5
            rel = np.arctan2(ys, xs) - pose[2]
            rel = np.arctan2(np.sin(rel), np.cos(rel))
            left = int(np.count_nonzero(near & (rel > math.radians(20)) & (rel < math.radians(160))))
            right = int(np.count_nonzero(near & (rel < -math.radians(20)) & (rel > -math.radians(160))))
        side = "left" if left > right else "right" if right > left else random.choice(("left", "right"))
        self.get_logger().info(f"recovery: unexplored edge cells left {left}, right {right} -> turn {side}")
        return side

    def on_safety(self, m: String) -> None:
        self.safety = m.data
        # camera blind = no depth frames at all: a short dropout only pauses (below); a long one backs up + turns
        if "camera blind" in m.data:
            if self.blind_since is None:
                self.blind_since = time.monotonic()
        else:
            self.blind_since = None
        # A short camera / odometry dropout makes goal_mux cancel the goal (reported as ABORTED). That is not
        # a wall: remember it so on_result neither blacklists the goal nor backs up + turns (4 Dec 2026: every
        # ~1 s depth blip under load did exactly that, and Scout circled the same spot instead of going ahead).
        if m.data.startswith("STOP") and not ("floor" in m.data or "obstacle" in m.data):
            self.sensor_stop_t = time.monotonic()

    def start_recovery(self, why: str) -> None:
        now = time.monotonic()
        if not self.g("recover") or self.rec is not None or now - self.rec_done_t < float(self.g("recover_cooldown_s")):
            return
        self.rec_count += 1
        if self.rec_count > int(self.g("recover_max")):
            self.paused_until = now + 30.0
            self.rec_count = 0
            self.reply.publish(String(data="I keep running into drops or walls here, so I'm pausing for 30 s. "
                                           "Drive me somewhere more open, or say stop."))
            return
        self.cancel()
        pose = self.robot_pose(self.map.header.frame_id or self.g("map_frame")) if self.map is not None else None
        if pose is not None:          # the spot ahead is no-go for explore / roam goals
            self.blacklist.append((pose[0] + 0.5 * math.cos(pose[2]), pose[1] + 0.5 * math.sin(pose[2])))
        self.get_logger().warn(f"recovery ({why}): backing up, then turning towards unexplored space")
        self.set_state(f"recovering from {why}: backing up")
        self.rec = {"phase": "back", "t0": now, "why": why}

    def recover_tick(self) -> None:
        r = self.rec
        if r is None:
            return
        if not self.approved:                       # STOP / human mode / brakes on: abandon at once
            self.rec = None
            self.cmd_pub.publish(Twist())
            return
        now = time.monotonic()
        t = Twist()
        if r["phase"] == "back":
            if now - r["t0"] < float(self.g("recover_back_s")):
                t.linear.x = -abs(float(self.g("recover_speed")))
            else:
                r.update(phase="turn", side=self.pick_side(), t0=now, turned=0.0, last_yaw=self.odom_yaw)
                self.set_state(f"recovering from {r['why']}: turning {r['side']}")
        if r["phase"] == "turn":
            if self.odom_yaw is not None and r["last_yaw"] is not None:
                d = self.odom_yaw - r["last_yaw"]
                r["turned"] += abs(math.atan2(math.sin(d), math.cos(d)))
            r["last_yaw"] = self.odom_yaw
            w = abs(float(self.g("recover_turn_speed")))
            # odometry silent / frozen: stop on time; never more than 2x the nominal 90-degree turn time
            nominal = math.radians(82) / w
            no_odom = self.odom_yaw is None or now - self.odom_t > 0.5
            stuck = r["turned"] < math.radians(41)                     # odometry not following the turn
            if r["turned"] >= math.radians(82) or ((no_odom or stuck) and now - r["t0"] > nominal) \
                    or now - r["t0"] > 2 * nominal:
                self.cmd_pub.publish(Twist())
                self.rec = None
                self.rec_done_t = now
                self.set_state("exploring")
                self.get_logger().info(f"recovery done (turned {math.degrees(r['turned']):.0f} deg)")
                return
            t.angular.z = w if r["side"] == "left" else -w
        self.cmd_pub.publish(t)

    def robot_xy(self, frame: str) -> Optional[Tuple[float, float]]:
        try:
            t = self.tf.lookup_transform(frame, self.g("base_frame"), Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def to_goal_frame(self, x: float, y: float) -> Optional[Tuple[float, float]]:
        src, dst = self.map.header.frame_id or self.g("map_frame"), self.g("goal_frame")
        if src == dst:
            return x, y
        try:
            t = self.tf.lookup_transform(dst, src, Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        return t.transform.translation.x + c * x - s * y, t.transform.translation.y + s * x + c * y

    def pick_goal(self) -> Optional[Tuple[float, float]]:
        m = self.map
        if m is None:
            self.get_logger().warn("no /map yet", throttle_duration_sec=10.0)
            return None
        i = m.info
        grid = np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width)
        robot = self.robot_pose(m.header.frame_id or self.g("map_frame"))
        if robot is None:
            self.get_logger().warn(f"no {m.header.frame_id}->{self.g('base_frame')} transform yet", throttle_duration_sec=10.0)
            return None
        clear = max(1, int(round(float(self.g("wall_clearance_m")) / i.resolution)))
        turn_w = float(self.g("turn_weight_m"))
        best, best_score = None, -1.0
        for cl in clusters(find_frontiers(grid)):
            if len(cl) < int(self.g("min_frontier_cells")):
                continue
            # goal = the cluster cell closest to its centroid that is clear of walls
            rs = np.array([c[0] for c in cl]); cs = np.array([c[1] for c in cl])
            order = np.argsort((rs - rs.mean()) ** 2 + (cs - cs.mean()) ** 2)
            cell = next(((int(rs[k]), int(cs[k])) for k in order[:50] if clear_of_walls(grid, rs[k], cs[k], clear)), None)
            if cell is None:
                continue
            x = i.origin.position.x + (cell[1] + 0.5) * i.resolution
            y = i.origin.position.y + (cell[0] + 0.5) * i.resolution
            d = math.hypot(x - robot[0], y - robot[1])
            if d < float(self.g("min_goal_dist_m")):
                continue
            if any(math.hypot(x - bx, y - by) < float(self.g("blacklist_radius_m")) for bx, by in self.blacklist):
                continue
            if self.near_hazard(x, y):
                continue
            score = frontier_score(len(cl), d, heading_to(robot[0], robot[1], robot[2], x, y), turn_w)
            if score > best_score:
                best, best_score = (x, y), score
        return best

    def pick_wander_goal(self) -> Optional[Tuple[float, float]]:
        """Last resort so autonomous mode keeps moving: a point wander_m away, straight ahead first, then
        turned +-45, +-90, 135, 180 deg. Ignores the SLAM grid (it can be wrong); Nav2's live obstacle
        costmap plans around what the camera sees, and a failed try is blacklisted like any goal."""
        frame = self.map.header.frame_id or self.g("map_frame")
        try:
            t = self.tf.lookup_transform(frame, self.g("base_frame"), Time())
        except TransformException:
            return None
        q, x0, y0 = t.transform.rotation, t.transform.translation.x, t.transform.translation.y
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        d = float(self.g("wander_m"))
        avoid = list(self.blacklist)[-20:] + list(self.recent)[-3:]
        for deg in (0, 45, -45, 90, -90, 135, -135, 180):
            a = yaw + math.radians(deg)
            x, y = x0 + d * math.cos(a), y0 + d * math.sin(a)
            if any(math.hypot(x - ax, y - ay) < float(self.g("blacklist_radius_m")) for ax, ay in avoid):
                continue
            if self.near_hazard(x, y):
                continue
            return x, y
        self.blacklist.clear()             # boxed in by old failures: forget them and try again next tick
        return None

    def pick_roam_goal(self) -> Optional[Tuple[float, float]]:
        """A random free cell roam_min_m..roam_max_m away, clear of walls, away from recent/failed goals."""
        m = self.map
        i = m.info
        grid = np.asarray(m.data, dtype=np.int8).reshape(i.height, i.width)
        robot = self.robot_xy(m.header.frame_id or self.g("map_frame"))
        if robot is None:
            return None
        clear = max(1, int(round(float(self.g("wall_clearance_m")) / i.resolution)))
        rows, cols = np.nonzero((grid >= 0) & (grid <= 25))
        if rows.size == 0:
            return None
        xs = i.origin.position.x + (cols + 0.5) * i.resolution
        ys = i.origin.position.y + (rows + 0.5) * i.resolution
        d = np.hypot(xs - robot[0], ys - robot[1])
        ok = np.nonzero((d >= float(self.g("roam_min_m"))) & (d <= float(self.g("roam_max_m"))))[0]
        avoid = list(self.blacklist) + list(self.recent)
        for k in random.sample(list(ok), min(len(ok), 200)):
            x, y = float(xs[k]), float(ys[k])
            if any(math.hypot(x - ax, y - ay) < float(self.g("blacklist_radius_m")) for ax, ay in avoid):
                continue
            if self.near_hazard(x, y):
                continue
            if clear_of_walls(grid, int(rows[k]), int(cols[k]), clear):
                return x, y
        return None

    # ------------------------------------------------------------------ loop
    def tick(self) -> None:
        if self.approved:
            self.refresh_map()
        if not self.approved or self.busy or self.rec is not None:
            return
        if self.safety.startswith("STOP") and ("floor" in self.safety or "obstacle" in self.safety):
            self.start_recovery("a floor drop" if "floor" in self.safety else "an obstacle")
            return
        # 5 Dec 2026: the camera stayed blind (no depth frames) for blind_recover_s with the motors released:
        # back up a little and turn towards the side with more unexplored space (50/50 on a tie).
        if self.blind_since is not None and time.monotonic() - self.blind_since >= float(self.g("blind_recover_s")):
            self.blind_since = None                  # once per blind spell
            self.start_recovery("a blind camera")
            return
        if time.monotonic() < self.paused_until:
            return
        with self.lock:
            active = self.goal_handle is not None
        if active:
            if time.monotonic() - self.goal_t > float(self.g("goal_timeout_s")):
                self.get_logger().warn("explore goal timed out: blacklisting it")
                self.blacklist.append(self.goal_xy_map)
                self.cancel()
            return
        goal = self.pick_goal()
        roaming = False
        if goal is None and self.g("roam") and self.map is not None:
            goal, roaming = self.pick_roam_goal(), True
            if goal is None:
                roaming = False
        wandering = False
        if goal is None and self.g("wander") and self.map is not None:
            goal, wandering = self.pick_wander_goal(), True
            if goal is None:
                wandering = False
        if goal is None:
            if self.map is None or self.robot_xy(self.map.header.frame_id or "map") is None:
                return
            now = time.monotonic()
            if self.nogoal_since is None:
                self.nogoal_since = now
            known = int(np.count_nonzero(np.asarray(self.map.data, dtype=np.int8) >= 0))
            if known < int(self.g("min_known_cells")):
                self.set_state("waiting for the map to grow")
                if now - self.nogoal_since >= float(self.g("finish_after_s")) and not self.empty_told:
                    self.empty_told = True
                    self.reply.publish(String(data="I can't find anything to explore yet: the map is still almost "
                                                   "empty. Is Scout on the floor with the camera seeing the floor?"))
                return
            if now - self.nogoal_since >= float(self.g("finish_after_s")) and not self.finished_told:
                self.finished_told = True
                self.reply.publish(String(data="Exploration finished: no unexplored edges left that I can reach."))
                self.set_state("finished")
            return
        self.nogoal_since = None
        gxy = self.to_goal_frame(*goal)
        if gxy is None:
            self.get_logger().warn("no transform to the goal frame yet", throttle_duration_sec=10.0)
            return
        if not self.client.server_is_ready():
            self.set_state("waiting for goal_mux / Nav2")
            return
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = self.g("goal_frame")
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = gxy
        # Face the way Scout travels (5 Dec 2026). w = 1 meant "end facing +x": Nav2 turns to the goal heading
        # on arrival, so every goal ended with a turn on the spot towards +x, whichever way Scout came.
        here = self.robot_xy(self.g("goal_frame"))
        yaw = math.atan2(gxy[1] - here[1], gxy[0] - here[0]) if here is not None else 0.0
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        self.busy = True
        self.goal_xy_map = goal
        self.recent.append(goal)
        self.get_logger().info(f"explore goal ({goal[0]:.2f}, {goal[1]:.2f}) map -> ({gxy[0]:.2f}, {gxy[1]:.2f}) {self.g('goal_frame')}")
        self.set_state(f"{'wandering' if wandering else 'roaming' if roaming else 'exploring'}: "
                       f"going to ({goal[0]:.1f}, {goal[1]:.1f})")
        self.client.send_goal_async(msg).add_done_callback(self.on_accept)

    def on_accept(self, fut) -> None:
        self.busy = False
        h = fut.result()
        if not h.accepted:
            self.get_logger().info("explore goal rejected (goal_mux busy, not approved or safety stop)")
            return
        if not self.approved:
            h.cancel_goal_async()
            return
        with self.lock:
            self.goal_handle, self.goal_t = h, time.monotonic()
        h.get_result_async().add_done_callback(lambda f, h=h: self.on_result(h, f))

    def on_preempted(self, m: String) -> None:
        if m.data.strip() == "explore":
            self.preempted_t = time.monotonic()

    def on_result(self, h, fut) -> None:
        status = fut.result().status
        with self.lock:
            if self.goal_handle is h:
                self.goal_handle = None
        if status != GoalStatus.STATUS_SUCCEEDED and time.monotonic() - self.preempted_t < 3.0:
            # replaced by an operator / agent goal (5 Dec 2026): not a wall, no blacklist, no back-up
            self.get_logger().info("explore goal replaced by a higher-priority goal: not a wall, will try it again")
        elif status != GoalStatus.STATUS_SUCCEEDED and self.approved \
                and time.monotonic() - self.sensor_stop_t < float(self.g("sensor_stop_grace_s")):
            self.get_logger().info(f"explore goal interrupted by a sensor dropout ({self.safety[:60]}): "
                                   "not a wall, will try it again")
        elif status != GoalStatus.STATUS_SUCCEEDED and self.approved:
            self.blacklist.append(self.goal_xy_map)
            self.get_logger().info(f"explore goal ended with status {status}: blacklisted, picking another")
            if status == GoalStatus.STATUS_ABORTED:          # Nav2 gave up: wall / no way through
                self.start_recovery("a wall")
        elif status == GoalStatus.STATUS_SUCCEEDED:
            self.rec_count = 0
            self.get_logger().info("explore goal reached")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
