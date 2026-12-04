from __future__ import annotations

import math
import re
import threading
from collections import deque
from dataclasses import dataclass, replace
from enum import Enum
from time import monotonic, time
from typing import Callable, Deque, Dict, Iterable, List, Optional, Sequence, Set, Tuple


class AgentMode(str, Enum):
    HUMAN_MONITORING = "HUMAN_MONITORING"
    AUTONOMOUS_AGENT = "AUTONOMOUS_AGENT"


class DecisionType(str, Enum):
    INVESTIGATE = "INVESTIGATE"
    REPLAN = "REPLAN"
    ALERT = "ALERT"
    IDLE = "IDLE"


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class SemanticObject:
    object_id: str
    class_label: str
    confidence: Optional[float] = None
    distance_m: Optional[float] = None
    description: str = ""
    scene_summary: str = ""
    # Object position in the MAP frame, if the perception side knows it.
    position: Optional[Tuple[float, float, float]] = None
    # Angle of the object from the camera axis (radians, left positive).
    # Lets the engine estimate a position when `position` is missing.
    bearing_rad: Optional[float] = None


@dataclass(frozen=True)
class SemanticScene:
    objects: Sequence[SemanticObject]
    scene_summary: str = ""
    timestamp: Optional[float] = None


@dataclass(frozen=True)
class NavResult:
    success: bool
    status: str
    final_pose: Optional[Pose2D] = None


@dataclass(frozen=True)
class AgentDecision:
    decision_type: DecisionType
    priority: float
    reason: str
    object_id: Optional[str] = None
    class_label: Optional[str] = None
    target_pose: Optional[Pose2D] = None
    alert_level: str = "INFO"
    requires_navigation: bool = False
    # True when the action node must cancel the current NAV2 goal now.
    cancel_navigation: bool = False


@dataclass(frozen=True)
class EventRecord:
    timestamp: float
    event_type: str
    object_id: Optional[str]
    summary: str


_LEVEL_RANK = {"CRITICAL": 2, "WARNING": 1}


class DecisionEngine:
    """Stateful semantic decision engine independent of ROS transport.

    All public methods are thread-safe (one re-entrant lock).
    All poses/positions are expected in the MAP frame.

    Hazards come in two tiers:
      CRITICAL - fire, smoke, leaks, fallen person, sparks ... : alert AND cancel
                 the robot's own autonomous goal immediately (original behaviour).
      WARNING  - wet floor, stairs/drop-offs, sharp objects, loose cables ... :
                 alert (rate limited) but navigation is NOT cancelled and normal
                 investigation of other objects carries on. The robot just never
                 drives to a hazard object or to a spot next to a remembered one.
    """

    # ----------------------------------------------------------- hazard data
    # Everything below is matched on normalised text (lower case, "_" and "-"
    # turned into spaces) as whole words / phrases, plus an optional plural, so
    # "fire" does not match "fireplace" and "fell" does not match "fellow".

    # CRITICAL keywords (the original 14 + new cases).
    HAZARD_KEYWORDS: Set[str] = frozenset(
        {
            # original
            "blocked",
            "broken glass",
            "danger",
            "emergency",
            "fallen",
            "fell",
            "fire",
            "flame",
            "hazard",
            "leak",
            "obstruction",
            "smoke",
            "spill",
            "unsafe",
            # new: fire / explosion / electrical
            "on fire",
            "burning",
            "explosion",
            "explosive",
            "spark",
            "sparking",
            "short circuit",
            "exposed wire",
            "live wire",
            "electric shock",
            "electrocution",
            "overheating",
            # new: air / liquid / structure
            "toxic",
            "fumes",
            "flood",
            "flooded",
            "flooding",
            "collapse",
            "collapsed",
            "falling debris",
            # new: people in trouble
            "person down",
            "man down",
            "unconscious",
            "unresponsive",
            "bleeding",
            "injured",
            # added 3 Dec 2026 (additive only; existing words unchanged)
            # gas / fire not yet in flames
            "gas leak",
            "gas smell",
            "smell of gas",
            "carbon monoxide",
            "smoldering",
            "smouldering",
            "ember",
            "arcing",
            # chemical / biological
            "acid",
            "corrosive",
            "biohazard",
            "radioactive",
            # people in trouble
            "trapped",
            "not breathing",
            "seizure",
            "choking",
            "drowning",
            # security
            "weapon",
            "firearm",
        }
    )
    # WARNING keywords (alert only, no goal cancel).
    WARNING_KEYWORDS: Set[str] = frozenset(
        {
            "wet floor",
            "wet ground",
            "slippery",
            "puddle",
            "water on the floor",
            "liquid on the floor",
            "stair",
            "staircase",
            "escalator",
            "cliff",
            "ledge",
            "drop off",
            "open hole",
            "hole in the floor",
            "manhole",
            "sharp",
            "knife",
            "scissors",
            "blade",
            "cable on the floor",
            "cables on the floor",
            "wire on the floor",
            "wires on the floor",
            "loose cable",
            "loose wire",
            "trailing cable",
            "trip hazard",
            "tripping hazard",
            "debris",
            "shattered",
            "broken",
            "chemical",
            "forklift",
            # added 3 Dec 2026 (additive only)
            # terrain a small, low robot cannot handle
            "uneven floor",
            "uneven ground",
            "pothole",
            "step down",
            "curb",
            "kerb",
            # slippery surfaces
            "icy",
            "ice on the floor",
            "oil on the floor",
            "grease",
            # sharp / falling / pressurised
            "glass shard",
            "nail on the floor",
            "nails on the floor",
            "barbed wire",
            "ladder",
            "gas cylinder",
            "propane",
            "hot surface",
        }
    )
    # "obstacle" is intentionally NOT a hazard: a plain obstacle is something to
    # investigate (score 60), not a CRITICAL alert.
    HAZARD_CLASSES: Set[str] = frozenset(
        {
            "fire",
            "flame",
            "smoke",
            "hazard",
            "spill",
            "explosion",
            "sparks",
            "broken glass",
            "person down",
            "fallen person",
            "gas leak",
            "exposed wire",
            # added 3 Dec 2026 (detector labels, additive only)
            "gun",
            "firearm",
            "weapon",
        }
    )
    WARNING_CLASSES: Set[str] = frozenset(
        {
            "knife",
            "scissors",
            "wet floor",
            "puddle",
            "stairs",
            "staircase",
            "cliff",
            "hole",
            "manhole",
            "cable",
            "loose cable",
            "forklift",
            # added 3 Dec 2026 (detector labels, additive only)
            "ladder",
            "gas cylinder",
            "pothole",
        }
    )
    # Phrases that contain a hazard word but are harmless ("fire extinguisher").
    BENIGN_PHRASES: Set[str] = frozenset(
        {
            "fire extinguisher",
            "fire exit",
            "fire alarm",
            "fire door",
            "fire escape",
            "fire hydrant",
            "fire hose",
            "fire blanket",
            "fire safety",
            "fire sprinkler",
            "fire truck",
            "smoke detector",
            "smoke alarm",
            "smoke free",
            "fallen leaves",
            "fallen leaf",
            "emergency exit",
            "emergency light",
            "emergency lighting",
            "emergency stop",
        }
    )
    # A person described as lying on the floor / collapsed / injured.
    PERSON_LABELS: Set[str] = frozenset({"person", "people", "man", "woman", "child", "kid", "human", "worker"})
    _PERSON_WORDS = re.compile(r"\b(?:person|people|man|woman|child|kid|boy|girl|human|worker)\b")
    _PERSON_DOWN = re.compile(
        r"\b(?:(?:lying|laying|sprawled|slumped)\s+(?:on the (?:floor|ground)|down|motionless|face down)"
        r"|collapsed|unconscious|unresponsive|injured|bleeding|fallen|fell|passed out)\b"
    )

    CLASS_PRIORITY: Dict[str, float] = {
        "person": 80.0,
        "door": 65.0,
        "obstacle": 60.0,
        "table": 35.0,
        "chair": 30.0,
    }

    def __init__(
        self,
        mode: AgentMode = AgentMode.HUMAN_MONITORING,
        history_size: int = 100,
        investigation_threshold: float = 60.0,
        alert_cooldown_s: float = 5.0,
        standoff_m: float = 1.0,
        standoff_step_m: float = 0.5,
        max_replans: int = 2,
        cancel_ack_timeout_s: float = 3.0,
        clock: Callable[[], float] = monotonic,
        novelty_until_visited: bool = True,
        revisit_radius_m: float = 0.75,
        hazard_keepout_m: float = 1.5,
        hazard_memory_s: float = 120.0,
        nav_watchdog_s: float = 150.0,
    ) -> None:
        self.mode = mode
        self.visited_object_ids: Set[str] = set()
        self.failed_object_ids: Set[str] = set()
        self.navigation_in_progress = False
        self.event_history_buffer: Deque[EventRecord] = deque(maxlen=history_size)
        self.object_position_map: Dict[str, Tuple[float, float, float]] = {}

        self._lock = threading.RLock()
        self._clock = clock
        self._seen_object_ids: Set[str] = set()
        self._last_description: Dict[str, str] = {}
        self._class_of: Dict[str, str] = {}
        self._estimate_distance: Dict[str, float] = {}
        self._attempts: Dict[str, int] = {}
        self._last_robot_pose: Optional[Pose2D] = None
        # object_id -> (map position, level, last seen time)
        self._hazard_log: Dict[str, Tuple[Tuple[float, float, float], str, float]] = {}

        self._pending_object_id: Optional[str] = None
        self._pending_class_label: Optional[str] = None
        self._pending_target_pose: Optional[Pose2D] = None
        self._pending_standoff: float = standoff_m
        self._nav_started_at: Optional[float] = None
        # Set when we asked for a cancel and are waiting for NAV2's reply, so
        # that reply is not mistaken for a failure of a new goal.
        self._awaiting_cancel_ack_at: Optional[float] = None

        self._investigation_threshold = investigation_threshold
        self._alert_cooldown_s = alert_cooldown_s
        self._standoff_m = standoff_m
        self._standoff_step_m = standoff_step_m
        self._max_replans = max_replans
        self._cancel_ack_timeout_s = cancel_ack_timeout_s
        self._novelty_until_visited = novelty_until_visited
        self._revisit_radius_m = revisit_radius_m
        self._hazard_keepout_m = hazard_keepout_m
        self._hazard_memory_s = hazard_memory_s
        self._nav_watchdog_s = nav_watchdog_s
        self._last_alert_at: Dict[str, float] = {}

        critical = {self._norm(k) for k in self.HAZARD_KEYWORDS}
        warning = {self._norm(k) for k in self.WARNING_KEYWORDS}
        self._critical_re = self._word_regex(critical)
        self._warning_re = self._word_regex(warning)
        self._benign_re = self._word_regex({self._norm(k) for k in self.BENIGN_PHRASES})
        self._negated_re = re.compile(
            r"\b(?:no|not|without|free of)\s+(?:(?:any|visible|a|an|the|sign of|signs of)\s+)*"
            r"(?:" + self._alternation(critical | warning) + r")(?:s|es)?\b"
        )
        self._critical_classes = {self._norm(c) for c in self.HAZARD_CLASSES}
        self._warning_classes = {self._norm(c) for c in self.WARNING_CLASSES}

    # ------------------------------------------------------------------ API

    def clear_memory(self) -> None:
        """Forget every object, visit, hazard and event (operator pressed "Clear memory")."""
        with self._lock:
            for s in (self.visited_object_ids, self.failed_object_ids, self._seen_object_ids):
                s.clear()
            for d in (self.object_position_map, self._last_description, self._class_of, self._estimate_distance,
                      self._attempts, self._hazard_log, self._last_alert_at):
                d.clear()
            self.event_history_buffer.clear()

    def set_mode(self, mode: str | AgentMode) -> AgentMode:
        """Raises ValueError for an unknown mode string; callers must catch."""
        new_mode = self._normalize_mode(mode)
        with self._lock:
            self.mode = new_mode
            if new_mode is AgentMode.HUMAN_MONITORING:
                if self.navigation_in_progress:
                    # The action node cancels on the mode change; ignore the
                    # CANCELED result that follows.
                    self._awaiting_cancel_ack_at = self._clock()
                self._clear_pending()
            return self.mode

    def process_scene(
        self,
        scene: SemanticScene,
        robot_pose: Optional[Pose2D] = None,
        timestamp: Optional[float] = None,
    ) -> AgentDecision:
        with self._lock:
            observed_at = timestamp if timestamp is not None else scene.timestamp or time()
            objects = [obj for obj in scene.objects if obj.object_id]
            if robot_pose is not None:
                self._last_robot_pose = robot_pose
            self._expire_cancel_ack()
            self._expire_navigation(observed_at)

            if self._novelty_until_visited:
                # "New" means "not handled yet", so objects first seen while the
                # robot was busy (or in human mode) are still worth a visit.
                known_object_ids = set(self.visited_object_ids) | set(self.failed_object_ids)
            else:
                known_object_ids = set(self._seen_object_ids)
            self._remember_scene(objects, scene.scene_summary, robot_pose, observed_at)
            self._remember_hazards(objects, observed_at)

            alert = self._build_alert_decision(objects, scene.scene_summary)
            if alert is not None:
                critical = alert.alert_level == "CRITICAL"
                key = alert.object_id or "__scene__"
                if critical and self._cancel_if_navigating(observed_at):
                    # Safety first: cancel and alert immediately, no cooldown.
                    alert = replace(alert, cancel_navigation=True)
                else:
                    last = self._last_alert_at.get(key)
                    if last is not None and 0.0 <= observed_at - last < self._alert_cooldown_s:
                        if critical:
                            return self._idle("alert suppressed (cooldown active)")
                        alert = None  # WARNING in cooldown: carry on as normal
                if alert is not None:
                    self._last_alert_at[key] = observed_at
                    self._record(observed_at, DecisionType.ALERT.value, alert.object_id, alert.reason)
                    return alert

            if self.mode is not AgentMode.AUTONOMOUS_AGENT:
                return self._idle("human monitoring mode is active")

            if self.navigation_in_progress:
                return self._idle("navigation is already in progress")

            if self._awaiting_cancel_ack_at is not None:
                return self._idle("waiting for navigation cancel to finish")

            pose = robot_pose or self._last_robot_pose
            if pose is None:
                return self._idle("robot pose unknown")

            candidate = self._select_investigation_candidate(objects, known_object_ids, observed_at, pose)
            if candidate is None:
                return self._idle("no new high-priority target with a known position")

            target_pose = self._standoff_pose(self._position_of(candidate), pose, self._standoff_m)
            decision = AgentDecision(
                decision_type=DecisionType.INVESTIGATE,
                priority=self._score_object(candidate, known_object_ids),
                object_id=candidate.object_id,
                class_label=candidate.class_label,
                target_pose=target_pose,
                reason=f"new prioritized {candidate.class_label or 'object'} detected",
                requires_navigation=True,
            )
            self.navigation_in_progress = True
            self._nav_started_at = self._clock()
            self._pending_object_id = candidate.object_id
            self._pending_class_label = candidate.class_label
            self._pending_target_pose = target_pose
            self._pending_standoff = self._standoff_m
            self._attempts.setdefault(candidate.object_id, 0)
            self._record(observed_at, DecisionType.INVESTIGATE.value, candidate.object_id, decision.reason)
            return decision

    def process_nav_result(
        self,
        result: NavResult,
        timestamp: Optional[float] = None,
    ) -> Optional[AgentDecision]:
        with self._lock:
            observed_at = timestamp if timestamp is not None else time()
            status = (result.status or "").upper()
            self._expire_cancel_ack()

            # Reply to a cancel we requested: not a failure, never replan.
            if self._awaiting_cancel_ack_at is not None:
                self._awaiting_cancel_ack_at = None
                self._record(observed_at, "NAVIGATION_CANCEL_ACK", None, f"cancel acknowledged ({status or 'n/a'})")
                return None

            pending_id = self._pending_object_id
            if not self.navigation_in_progress or pending_id is None:
                # Not our goal (e.g. a human-issued goal): ignore.
                self._record(observed_at, "NAVIGATION_RESULT_IGNORED", None, f"no pending goal ({status or 'n/a'})")
                return None

            pending_class = self._pending_class_label
            standoff = self._pending_standoff
            self._clear_pending()

            if result.success or status == "SUCCEEDED":
                self.visited_object_ids.add(pending_id)
                self._attempts.pop(pending_id, None)
                self._record(observed_at, "NAVIGATION_SUCCEEDED", pending_id, "navigation goal reached")
                return None

            if status == "CANCELED":
                # Cancelled by someone else (operator/safety). Do not fight it.
                self._record(observed_at, "NAVIGATION_CANCELED", pending_id, "navigation canceled; no replan")
                return None

            # FAILED / ABORTED / anything else unsuccessful.
            attempts = self._attempts.get(pending_id, 0) + 1
            self._attempts[pending_id] = attempts
            position = self.object_position_map.get(pending_id)
            pose = result.final_pose or self._last_robot_pose

            if (
                self.mode is not AgentMode.AUTONOMOUS_AGENT
                or attempts > self._max_replans
                or position is None
                or pose is None
            ):
                self.failed_object_ids.add(pending_id)
                reason = f"gave up reaching {pending_class or 'object'} after {attempts} failed attempt(s)"
                self._record(observed_at, "NAVIGATION_GAVE_UP", pending_id, reason)
                if self.mode is not AgentMode.AUTONOMOUS_AGENT:
                    return None
                return AgentDecision(
                    decision_type=DecisionType.ALERT,
                    priority=70.0,
                    object_id=pending_id,
                    class_label=pending_class,
                    reason=reason,
                    alert_level="WARNING",
                )

            # Replan: approach from a bit further away each time.
            new_standoff = standoff + self._standoff_step_m
            target = self._standoff_pose(position, pose, new_standoff)
            reason = f"navigation {status.lower() or 'failed'}; replanning (attempt {attempts}/{self._max_replans})"
            self.navigation_in_progress = True
            self._nav_started_at = self._clock()
            self._pending_object_id = pending_id
            self._pending_class_label = pending_class
            self._pending_target_pose = target
            self._pending_standoff = new_standoff
            self._record(observed_at, DecisionType.REPLAN.value, pending_id, reason)
            return AgentDecision(
                decision_type=DecisionType.REPLAN,
                priority=90.0,
                object_id=pending_id,
                class_label=pending_class,
                target_pose=target,
                reason=reason,
                requires_navigation=True,
            )

    def get_summary(self, last_n: int = 5) -> str:
        """Short text for 'What have you observed?' style queries."""
        with self._lock:
            lines = [
                f"Mode: {self.mode.value}. Seen {len(self._seen_object_ids)} object(s), "
                f"visited {len(self.visited_object_ids)}, gave up on {len(self.failed_object_ids)}, "
                f"hazards remembered {len(self._hazard_log)}."
            ]
            for event in list(self.event_history_buffer)[-last_n:]:
                who = f" [{event.object_id}]" if event.object_id else ""
                lines.append(f"- {event.event_type}{who}: {event.summary}")
            return "\n".join(lines)

    # ------------------------------------------------------------ internals

    def _clear_pending(self) -> None:
        self.navigation_in_progress = False
        self._nav_started_at = None
        self._pending_object_id = None
        self._pending_class_label = None
        self._pending_target_pose = None

    def _cancel_if_navigating(self, timestamp: float) -> bool:
        """Cancel our own autonomous goal because of a hazard."""
        if self.mode is AgentMode.AUTONOMOUS_AGENT and self.navigation_in_progress:
            pending_id = self._pending_object_id
            self._clear_pending()
            self._awaiting_cancel_ack_at = self._clock()
            self._record(timestamp, "NAVIGATION_CANCEL_REQUESTED", pending_id, "hazard detected; cancelling goal")
            return True
        return False

    def _expire_cancel_ack(self) -> None:
        since = self._awaiting_cancel_ack_at
        if since is not None and self._clock() - since > self._cancel_ack_timeout_s:
            self._awaiting_cancel_ack_at = None

    def _expire_navigation(self, timestamp: float) -> None:
        """If a goal never reports back (action node died, message lost), give up
        on it instead of waiting forever."""
        started = self._nav_started_at
        if (
            self.navigation_in_progress
            and started is not None
            and self._clock() - started > self._nav_watchdog_s
        ):
            pending_id = self._pending_object_id
            if pending_id:
                self.failed_object_ids.add(pending_id)
            self._clear_pending()
            self._record(timestamp, "NAVIGATION_WATCHDOG", pending_id, "no /nav_result received; goal assumed lost")

    def _remember_scene(
        self,
        objects: Iterable[SemanticObject],
        scene_summary: str,
        robot_pose: Optional[Pose2D],
        timestamp: float,
    ) -> None:
        for obj in objects:
            oid = obj.object_id
            is_new = oid not in self._seen_object_ids
            self._seen_object_ids.add(oid)
            self._class_of[oid] = self._norm(obj.class_label)

            if obj.position is not None:
                # A real position always wins.
                self.object_position_map[oid] = obj.position
                self._estimate_distance.pop(oid, None)
            else:
                estimate = self._estimate_position(obj, robot_pose)
                if estimate is not None:
                    previous = self._estimate_distance.get(oid)
                    if oid not in self.object_position_map or (
                        previous is not None and obj.distance_m is not None and obj.distance_m < previous
                    ):
                        # First estimate, or a better (closer) one.
                        self.object_position_map[oid] = estimate
                        self._estimate_distance[oid] = float(obj.distance_m)

            # Log only new objects or changed descriptions (no per-frame spam).
            text = obj.description or scene_summary
            if is_new or self._last_description.get(oid) != text:
                self._last_description[oid] = text
                self._record(timestamp, "SEMANTIC_OBSERVATION", oid, text)

    def _remember_hazards(self, objects: Iterable[SemanticObject], now: float) -> None:
        """Remember where hazards were seen so we never plan a visit next to one."""
        for obj in objects:
            info = self._hazard_info(obj)
            if info is None:
                continue
            pos = self._position_of(obj)
            if pos is not None:
                self._hazard_log[obj.object_id] = (pos, info[0], now)
        stale = [k for k, (_, _, ts) in self._hazard_log.items() if now - ts > self._hazard_memory_s]
        for k in stale:
            del self._hazard_log[k]

    def _near_hazard(self, pos: Optional[Tuple[float, float, float]], now: float) -> bool:
        if pos is None or self._hazard_keepout_m <= 0.0:
            return False
        for hpos, _level, seen_at in self._hazard_log.values():
            if now - seen_at > self._hazard_memory_s:
                continue
            if math.hypot(pos[0] - hpos[0], pos[1] - hpos[1]) < self._hazard_keepout_m:
                return True
        return False

    def _is_revisit(self, obj: SemanticObject) -> bool:
        """Same kind of object, almost the same place as one we already handled
        (a tracker may hand out a new id for an object we already visited)."""
        if self._revisit_radius_m <= 0.0:
            return False
        pos = self._position_of(obj)
        if pos is None:
            return False
        label = self._norm(obj.class_label)
        for oid in self.visited_object_ids | self.failed_object_ids:
            if oid == obj.object_id or self._class_of.get(oid) != label:
                continue
            other = self.object_position_map.get(oid)
            if other is not None and math.hypot(pos[0] - other[0], pos[1] - other[1]) < self._revisit_radius_m:
                return True
        return False

    def _estimate_position(
        self,
        obj: SemanticObject,
        robot_pose: Optional[Pose2D],
    ) -> Optional[Tuple[float, float, float]]:
        """Robot pose + distance along the viewing direction (+ bearing if known)."""
        if robot_pose is None or obj.distance_m is None:
            return None
        distance = max(float(obj.distance_m), 0.0)
        heading = robot_pose.yaw + (obj.bearing_rad or 0.0)
        return (
            robot_pose.x + distance * math.cos(heading),
            robot_pose.y + distance * math.sin(heading),
            0.0,
        )

    def _position_of(self, obj: SemanticObject) -> Optional[Tuple[float, float, float]]:
        if obj.position is not None:
            return obj.position
        return self.object_position_map.get(obj.object_id)

    @staticmethod
    def _standoff_pose(
        position: Optional[Tuple[float, float, float]],
        robot: Pose2D,
        standoff: float,
    ) -> Optional[Pose2D]:
        """Goal `standoff` metres short of the object, facing it."""
        if position is None:
            return None
        dx = position[0] - robot.x
        dy = position[1] - robot.y
        dist = math.hypot(dx, dy)
        if dist < 1e-6:
            return Pose2D(robot.x, robot.y, robot.yaw)
        yaw = math.atan2(dy, dx)
        if dist <= standoff:
            return Pose2D(robot.x, robot.y, yaw)  # already close: just turn to face it
        k = (dist - standoff) / dist
        return Pose2D(robot.x + dx * k, robot.y + dy * k, yaw)

    def _build_alert_decision(
        self,
        objects: Sequence[SemanticObject],
        scene_summary: str,
    ) -> Optional[AgentDecision]:
        hazards = []
        for obj in objects:
            info = self._hazard_info(obj)
            if info is not None:
                hazards.append((obj, info))

        if not hazards:
            info = self._text_hazard(scene_summary)
            if info is None:
                return None
            critical = info[0] == "CRITICAL"
            return AgentDecision(
                decision_type=DecisionType.ALERT,
                priority=100.0 if critical else 75.0,
                reason=(
                    "safety-critical scene summary detected"
                    if critical
                    else f"hazard warning in scene summary ({info[1]})"
                ),
                alert_level=info[0],
            )

        hazard, (level, keyword) = max(
            hazards, key=lambda h: (_LEVEL_RANK[h[1][0]], self._score_object(h[0]))
        )
        critical = level == "CRITICAL"
        label = hazard.class_label or "object"
        detail = f" ({keyword})" if keyword else ""
        position = self._position_of(hazard)
        return AgentDecision(
            decision_type=DecisionType.ALERT,
            priority=100.0 if critical else 75.0,
            object_id=hazard.object_id,
            class_label=hazard.class_label,
            # Informational only (where the hazard is); not a navigation goal.
            target_pose=Pose2D(float(position[0]), float(position[1]), 0.0) if position else None,
            reason=(
                f"safety-critical {label} detected{detail}"
                if critical
                else f"hazard warning: {label} detected{detail}"
            ),
            alert_level=level,
        )

    def _select_investigation_candidate(
        self,
        objects: Sequence[SemanticObject],
        known_object_ids: Set[str],
        now: Optional[float] = None,
        pose: Optional[Pose2D] = None,
    ) -> Optional[SemanticObject]:
        now = now if now is not None else time()
        pose = pose or self._last_robot_pose
        candidates: List[SemanticObject] = []
        for obj in objects:
            if obj.object_id in self.visited_object_ids:
                continue
            if obj.object_id in self.failed_object_ids:
                continue
            if obj.object_id == self._pending_object_id:
                continue
            position = self._position_of(obj)
            if position is None:
                continue  # nowhere to navigate to
            if self._hazard_info(obj) is not None:
                continue  # never drive up to a hazard
            if self._is_revisit(obj):
                continue
            if self._near_hazard(position, now):
                continue
            if pose is not None and self._near_hazard(
                self._pose_xyz(self._standoff_pose(position, pose, self._standoff_m)), now
            ):
                continue  # the spot we would stand on is next to a hazard
            if self._score_object(obj, known_object_ids) < self._investigation_threshold:
                continue
            candidates.append(obj)

        if not candidates:
            return None
        return max(candidates, key=lambda obj: self._score_object(obj, known_object_ids))

    @staticmethod
    def _pose_xyz(pose: Optional[Pose2D]) -> Optional[Tuple[float, float, float]]:
        return None if pose is None else (pose.x, pose.y, 0.0)

    def _score_object(
        self,
        obj: SemanticObject,
        known_object_ids: Optional[Set[str]] = None,
    ) -> float:
        label = (obj.class_label or "").strip().lower()
        score = self.CLASS_PRIORITY.get(label, 40.0)

        if self._hazard_info(obj) is not None:
            score = 100.0

        known_ids = known_object_ids if known_object_ids is not None else self._seen_object_ids
        if obj.object_id not in known_ids:
            score += 20.0

        if obj.confidence is not None:
            confidence = max(0.0, min(float(obj.confidence), 1.0))
            score += confidence * 10.0

        if obj.distance_m is not None:
            distance = max(float(obj.distance_m), 0.0)
            if distance <= 0.75:
                score += 30.0
            elif distance <= 2.0:
                score += 15.0
            elif distance <= 5.0:
                score += 5.0

        return score

    # ------------------------------------------------------- hazard matching

    @staticmethod
    def _norm(text: Optional[str]) -> str:
        return re.sub(r"\s+", " ", re.sub(r"[_\-]+", " ", (text or "").lower())).strip()

    @staticmethod
    def _alternation(words: Iterable[str]) -> str:
        return "|".join(re.escape(w) for w in sorted(words, key=len, reverse=True))

    @classmethod
    def _word_regex(cls, words: Iterable[str]) -> "re.Pattern[str]":
        return re.compile(r"\b(?:" + cls._alternation(words) + r")(?:s|es)?\b")

    def _clean(self, text: Optional[str]) -> str:
        """Normalise, then drop harmless phrases ("fire extinguisher") and
        negated ones ("no smoke", "without any spill") before matching."""
        t = self._norm(text)
        if not t:
            return ""
        t = self._benign_re.sub(" ", t)
        t = self._negated_re.sub(" ", t)
        return t

    def _text_hazard(self, text: Optional[str], person_ctx: bool = False) -> Optional[Tuple[str, Optional[str]]]:
        """(level, matched phrase) for hazard words in free text, else None."""
        t = self._clean(text)
        if not t:
            return None
        if self._PERSON_DOWN.search(t) and (person_ctx or self._PERSON_WORDS.search(t)):
            return ("CRITICAL", "person down")
        m = self._critical_re.search(t)
        if m:
            return ("CRITICAL", m.group(0))
        m = self._warning_re.search(t)
        if m:
            return ("WARNING", m.group(0))
        return None

    def _hazard_info(self, obj: SemanticObject) -> Optional[Tuple[str, Optional[str]]]:
        """Per-object check only; a hazard word in the scene summary is
        handled separately as a scene-level alert."""
        label = self._norm(obj.class_label)
        if label in self._critical_classes:
            return ("CRITICAL", None)
        if label in self._warning_classes:
            return ("WARNING", None)
        return self._text_hazard(obj.description, person_ctx=label in self.PERSON_LABELS)

    def _is_hazard(self, obj: SemanticObject) -> bool:
        return self._hazard_info(obj) is not None

    def _contains_hazard_text(self, text: str) -> bool:
        return self._text_hazard(text) is not None

    # ---------------------------------------------------------------- misc

    def _idle(self, reason: str) -> AgentDecision:
        return AgentDecision(
            decision_type=DecisionType.IDLE,
            priority=0.0,
            reason=reason,
        )

    def _record(
        self,
        timestamp: float,
        event_type: str,
        object_id: Optional[str],
        summary: str,
    ) -> None:
        self.event_history_buffer.append(
            EventRecord(
                timestamp=timestamp,
                event_type=event_type,
                object_id=object_id,
                summary=summary,
            )
        )

    def _normalize_mode(self, mode: str | AgentMode) -> AgentMode:
        if isinstance(mode, AgentMode):
            return mode

        normalized = str(mode or "").strip().upper().replace(" ", "_")
        if normalized in {"AUTONOMOUS", "AUTO", "AUTONOMOUS_AGENT", "SELF_DIRECTED"}:
            return AgentMode.AUTONOMOUS_AGENT
        if normalized in {
            "HUMAN",
            "HUMAN_MONITORING",
            "MONITORING",
            "SUPERVISED",
            "SUPERVISED_CONTROL",
        }:
            return AgentMode.HUMAN_MONITORING
        raise ValueError(f"unsupported agent mode: {mode!r}")
