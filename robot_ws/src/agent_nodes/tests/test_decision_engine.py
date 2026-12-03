"""Engine tests (no ROS needed): python -m pytest tests -q"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "agent_nodes"))

import pytest  # noqa: E402

from decision_engine import (  # noqa: E402
    AgentMode,
    DecisionEngine,
    DecisionType,
    NavResult,
    Pose2D,
    SemanticObject,
    SemanticScene,
)


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def obj(oid, label, dist=2.0, desc="", conf=0.9, pos=None, bearing=None):
    return SemanticObject(oid, label, conf, dist, desc, "", pos, bearing)


def scene(*objs, summary=""):
    return SemanticScene(list(objs), summary)


POSE = Pose2D(0.0, 0.0, 0.0)


def engine(autonomous=True, **kw):
    clock = kw.pop("clock", Clock())
    e = DecisionEngine(clock=clock, **kw)
    if autonomous:
        e.set_mode("AUTONOMOUS_AGENT")
    return e


# ----------------------------------------------------- original behaviour


def test_human_mode_never_investigates():
    e = engine(autonomous=False)
    d = e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    assert d.decision_type is DecisionType.IDLE


def test_autonomous_investigates_person_with_standoff():
    e = engine()
    d = e.process_scene(scene(obj("p1", "person", dist=3.0)), POSE, 1.0)
    assert d.decision_type is DecisionType.INVESTIGATE
    assert d.object_id == "p1" and d.requires_navigation
    assert d.target_pose.x == pytest.approx(2.0)  # 3 m away, 1 m standoff
    assert e.navigation_in_progress


def test_no_second_goal_while_navigating():
    e = engine()
    e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    d = e.process_scene(scene(obj("p2", "person", pos=(0, 3, 0))), POSE, 2.0)
    assert d.decision_type is DecisionType.IDLE


def test_success_marks_visited_and_moves_on():
    e = engine()
    e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    assert e.process_nav_result(NavResult(True, "SUCCEEDED"), 2.0) is None
    assert "p1" in e.visited_object_ids
    d = e.process_scene(scene(obj("p1", "person"), obj("d1", "door", pos=(0, 2, 0))), POSE, 3.0)
    assert d.object_id == "d1"


def test_replan_then_give_up():
    e = engine(max_replans=2)
    e.process_scene(scene(obj("p1", "person", dist=4.0)), POSE, 1.0)
    d = e.process_nav_result(NavResult(False, "FAILED"), 2.0)
    assert d.decision_type is DecisionType.REPLAN
    assert d.target_pose.x == pytest.approx(2.5)  # standoff grew by 0.5
    d = e.process_nav_result(NavResult(False, "FAILED"), 3.0)
    assert d.decision_type is DecisionType.REPLAN
    d = e.process_nav_result(NavResult(False, "FAILED"), 4.0)
    assert d.decision_type is DecisionType.ALERT and d.alert_level == "WARNING"
    assert "p1" in e.failed_object_ids


def test_canceled_does_not_replan():
    e = engine()
    e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    assert e.process_nav_result(NavResult(False, "CANCELED"), 2.0) is None
    assert not e.navigation_in_progress


def test_critical_hazard_cancels_navigation_and_ack_is_swallowed():
    e = engine()
    e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    d = e.process_scene(scene(obj("f1", "fire", pos=(1, 1, 0))), POSE, 2.0)
    assert d.decision_type is DecisionType.ALERT and d.alert_level == "CRITICAL"
    assert d.cancel_navigation
    # NAV2 reports the cancel: must not be treated as a failure / replan
    assert e.process_nav_result(NavResult(False, "CANCELED"), 3.0) is None
    assert "p1" not in e.failed_object_ids


def test_critical_alert_cooldown():
    e = engine(autonomous=False)
    a = e.process_scene(scene(obj("f1", "fire", pos=(1, 1, 0))), POSE, 10.0)
    b = e.process_scene(scene(obj("f1", "fire", pos=(1, 1, 0))), POSE, 12.0)
    c = e.process_scene(scene(obj("f1", "fire", pos=(1, 1, 0))), POSE, 16.0)
    assert a.decision_type is DecisionType.ALERT
    assert b.decision_type is DecisionType.IDLE
    assert c.decision_type is DecisionType.ALERT


def test_original_keywords_still_critical():
    e = engine(autonomous=False)
    for word in ["blocked", "broken glass", "danger", "emergency", "fallen", "fell", "fire",
                 "flame", "hazard", "leak", "obstruction", "smoke", "spill", "unsafe"]:
        t = e._text_hazard(f"there is a {word} here")
        assert t is not None and t[0] == "CRITICAL", word


def test_whole_word_matching():
    e = engine(autonomous=False)
    assert e._text_hazard("a cosy fireplace and a fellow worker") is None


def test_scene_summary_hazard_alert():
    e = engine(autonomous=False)
    d = e.process_scene(scene(summary="room filled with smoke"), POSE, 1.0)
    assert d.alert_level == "CRITICAL" and "scene summary" in d.reason


# ------------------------------------------------------ new hazard cases


@pytest.mark.parametrize(
    "text",
    [
        "sparks coming from the socket", "a burning chair", "an explosion", "exposed wire on the wall",
        "toxic fumes near the door", "water flooding the corridor", "the ceiling collapsed",
        "an unconscious man", "a person lying on the floor", "a woman bleeding", "falling debris",
        "short circuit smell", "a child collapsed near the table", "person down",
    ],
)
def test_new_critical_cases(text):
    e = engine(autonomous=False)
    t = e._text_hazard(text)
    assert t is not None and t[0] == "CRITICAL", text


@pytest.mark.parametrize(
    "text",
    [
        "wet floor sign", "a puddle near the door", "stairs going down", "a knife on the table",
        "scissors on the desk", "cables on the floor", "a loose cable", "a broken chair",
        "shattered window", "a forklift", "a chemical bottle", "a trip hazard",
    ],
)
def test_new_warning_cases(text):
    e = engine(autonomous=False)
    t = e._text_hazard(text)
    # "trip hazard" also contains the word "hazard"; either tier is a hazard
    assert t is not None, text
    if "hazard" not in text:
        assert t[0] == "WARNING", text


@pytest.mark.parametrize(
    "text",
    [
        "a fire extinguisher on the wall", "green fire exit sign", "a smoke detector on the ceiling",
        "no smoke in the room", "there is no fire", "without any spill", "the door is not blocked",
        "emergency exit door", "a person sitting on the floor", "a man lying on the sofa",
        "fallen leaves outside", "a cat sleeping", "a clean corridor",
    ],
)
def test_harmless_text_is_not_a_hazard(text):
    e = engine(autonomous=False)
    assert e._text_hazard(text) is None, text


def test_person_down_by_class_and_description():
    e = engine(autonomous=False)
    d = e.process_scene(scene(obj("p1", "person", desc="lying on the floor", pos=(1, 0, 0))), POSE, 1.0)
    assert d.decision_type is DecisionType.ALERT and d.alert_level == "CRITICAL"
    assert "person down" in d.reason


def test_new_hazard_classes():
    e = engine(autonomous=False)
    for i, label in enumerate(["explosion", "sparks", "person_down", "Fallen Person", "gas leak"]):
        d = e.process_scene(scene(obj(f"h{i}", label, pos=(1, 0, 0))), POSE, 100.0 * (i + 1))
        assert d.alert_level == "CRITICAL", label
    for i, label in enumerate(["knife", "wet_floor", "stairs", "puddle"]):
        d = e.process_scene(scene(obj(f"w{i}", label, pos=(1, 0, 0))), POSE, 1000.0 + 100.0 * i)
        assert d.decision_type is DecisionType.ALERT and d.alert_level == "WARNING", label


def test_warning_hazard_does_not_cancel_navigation():
    e = engine()
    e.process_scene(scene(obj("p1", "person", dist=4.0)), POSE, 1.0)
    d = e.process_scene(scene(obj("w1", "wet floor", pos=(0, 3, 0))), POSE, 2.0)
    assert d.decision_type is DecisionType.ALERT and d.alert_level == "WARNING"
    assert not d.cancel_navigation
    assert e.navigation_in_progress  # still driving to p1


def test_critical_beats_warning_when_both_present():
    e = engine(autonomous=False)
    d = e.process_scene(scene(obj("w1", "knife", pos=(1, 0, 0)), obj("f1", "fire", pos=(2, 0, 0))), POSE, 1.0)
    assert d.alert_level == "CRITICAL" and d.object_id == "f1"


def test_warning_in_cooldown_does_not_block_investigation():
    e = engine()
    knife = obj("k1", "knife", pos=(0, 5, 0))
    d = e.process_scene(scene(knife), POSE, 10.0)
    assert d.decision_type is DecisionType.ALERT
    # next frame, knife still visible (alert cooldown), a person appears elsewhere
    d = e.process_scene(scene(knife, obj("p1", "person", dist=3.0)), POSE, 11.0)
    assert d.decision_type is DecisionType.INVESTIGATE and d.object_id == "p1"


def test_robot_never_investigates_a_hazard_object():
    e = engine()
    d = e.process_scene(scene(obj("k1", "knife", pos=(0, 5, 0)), obj("k2", "knife", pos=(0, 5, 0))), POSE, 10.0)
    assert d.decision_type is DecisionType.ALERT
    d = e.process_scene(scene(obj("k1", "knife", pos=(0, 5, 0))), POSE, 30.0)  # after cooldown: alert again
    assert d.decision_type is DecisionType.ALERT


def test_keepout_skips_targets_next_to_a_hazard():
    e = engine()
    e.process_scene(scene(obj("w1", "wet floor", pos=(3, 0, 0))), POSE, 1.0)  # alert, remembered
    d = e.process_scene(scene(obj("p1", "person", pos=(3.5, 0.5, 0))), POSE, 20.0)
    assert d.decision_type is DecisionType.IDLE  # 0.7 m from the wet floor
    d = e.process_scene(scene(obj("p2", "person", pos=(0, 4, 0))), POSE, 21.0)
    assert d.decision_type is DecisionType.INVESTIGATE and d.object_id == "p2"


def test_keepout_considers_the_standoff_spot_too():
    e = engine(hazard_keepout_m=1.5)
    e.process_scene(scene(obj("w1", "wet floor", pos=(2.0, 1.2, 0))), POSE, 1.0)
    # person at (4,0): 2.4 m from hazard, but the standoff spot (3,0) is 1.56 m away -> ok
    d = e.process_scene(scene(obj("p1", "person", pos=(4.0, 0.0, 0))), POSE, 20.0)
    assert d.decision_type is DecisionType.INVESTIGATE
    e2 = engine(hazard_keepout_m=1.5)
    e2.process_scene(scene(obj("w1", "wet floor", pos=(3.0, 1.0, 0))), POSE, 1.0)
    # standoff spot (3,0) is 1.0 m from the hazard -> skip
    d = e2.process_scene(scene(obj("p1", "person", pos=(4.0, 0.0, 0))), POSE, 20.0)
    assert d.decision_type is DecisionType.IDLE


def test_hazard_memory_expires():
    e = engine(hazard_memory_s=60.0)
    e.process_scene(scene(obj("w1", "wet floor", pos=(3, 0, 0))), POSE, 1.0)
    d = e.process_scene(scene(obj("p1", "person", pos=(3.5, 0.5, 0))), POSE, 100.0)
    assert d.decision_type is DecisionType.INVESTIGATE


# ------------------------------------------------- other autonomy fixes


def test_objects_seen_earlier_are_still_investigated():
    """Original logic dropped the +20 'new' bonus once an object had merely been
    seen, so a table seen in human mode was never visited."""
    e = engine(autonomous=False)
    e.process_scene(scene(obj("t1", "table", dist=2.0, pos=(2, 0, 0))), POSE, 1.0)
    e.set_mode("AUTONOMOUS_AGENT")
    d = e.process_scene(scene(obj("t1", "table", dist=2.0, pos=(2, 0, 0))), POSE, 2.0)
    assert d.decision_type is DecisionType.INVESTIGATE and d.object_id == "t1"
    e2 = engine(autonomous=False, novelty_until_visited=False)  # old behaviour
    e2.process_scene(scene(obj("t1", "table", dist=2.0, pos=(2, 0, 0))), POSE, 1.0)
    e2.set_mode("AUTONOMOUS_AGENT")
    d = e2.process_scene(scene(obj("t1", "table", dist=2.0, pos=(2, 0, 0))), POSE, 2.0)
    assert d.decision_type is DecisionType.IDLE


def test_same_object_with_new_id_is_not_revisited():
    e = engine()
    e.process_scene(scene(obj("p1", "person", pos=(3, 0, 0))), POSE, 1.0)
    e.process_nav_result(NavResult(True, "SUCCEEDED"), 2.0)
    d = e.process_scene(scene(obj("p9", "person", pos=(3.2, 0.1, 0))), POSE, 3.0)
    assert d.decision_type is DecisionType.IDLE
    d = e.process_scene(scene(obj("p10", "person", pos=(3.0, 5.0, 0))), POSE, 4.0)
    assert d.decision_type is DecisionType.INVESTIGATE


def test_navigation_watchdog_unsticks_the_engine():
    clock = Clock()
    e = engine(clock=clock, nav_watchdog_s=150.0)
    e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    clock.t += 100
    assert e.process_scene(scene(obj("p2", "person", pos=(0, 3, 0))), POSE, 2.0).decision_type is DecisionType.IDLE
    clock.t += 100
    d = e.process_scene(scene(obj("p2", "person", pos=(0, 3, 0))), POSE, 3.0)
    assert d.decision_type is DecisionType.INVESTIGATE and d.object_id == "p2"
    assert "p1" in e.failed_object_ids


def test_stale_cancel_ack_is_not_swallowed_later():
    clock = Clock()
    e = engine(clock=clock)
    e.process_scene(scene(obj("p1", "person")), POSE, 1.0)
    e.set_mode("HUMAN_MONITORING")  # expects a cancel ack that never arrives
    e.set_mode("AUTONOMOUS_AGENT")
    clock.t += 10
    d = e.process_scene(scene(obj("p2", "person", pos=(0, 3, 0))), POSE, 2.0)
    assert d.decision_type is DecisionType.INVESTIGATE
    r = e.process_nav_result(NavResult(False, "FAILED"), 3.0)
    assert r is not None and r.decision_type is DecisionType.REPLAN  # not swallowed as an ack


def test_position_estimate_uses_bearing():
    e = engine()
    d = e.process_scene(scene(obj("p1", "person", dist=3.0, bearing=1.5707963)), Pose2D(0, 0, 0), 1.0)
    assert d.decision_type is DecisionType.INVESTIGATE
    assert e.object_position_map["p1"][1] == pytest.approx(3.0, abs=1e-3)


def test_bad_mode_raises():
    with pytest.raises(ValueError):
        engine().set_mode("flying")
    assert AgentMode.AUTONOMOUS_AGENT == engine().set_mode("auto")
