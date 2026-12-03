"""Tests for the 3 Dec 2026 hazard additions (no ROS needed).

1. Every added keyword / class is detected at the intended level.
2. Negations and harmless look-alikes do not alert.
3. Equivalence: on a corpus that uses none of the new words, the engine makes
   exactly the same decisions as the 29 Nov version (tests/reference_engine_29nov.py).
"""
import importlib.util
import os
import sys

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..", "agent_nodes"))

import pytest  # noqa: E402

import decision_engine as new  # noqa: E402

_spec = importlib.util.spec_from_file_location("engine_29nov", os.path.join(HERE, "reference_engine_29nov.py"))
old = importlib.util.module_from_spec(_spec)
sys.modules["engine_29nov"] = old
_spec.loader.exec_module(old)


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def make(mod, autonomous=True):
    e = mod.DecisionEngine(clock=Clock())
    if autonomous:
        e.set_mode("AUTONOMOUS_AGENT")
    return e


def scene(mod, label, desc="", dist=2.0, oid="o1", summary=""):
    o = mod.SemanticObject(oid, label, 0.9, dist, desc, "", None, None)
    return mod.SemanticScene([o], summary)


POSE_NEW = new.Pose2D(0.0, 0.0, 0.0)

NEW_CRITICAL = [
    "there is a gas leak near the stove", "strong gas smell in the room", "a smell of gas",
    "carbon monoxide alarm area", "smoldering cardboard", "smouldering bin", "glowing ember on the floor",
    "wire arcing behind the panel", "acid container tipped over", "corrosive liquid",
    "biohazard bag", "radioactive symbol on a drum", "someone trapped under a shelf",
    "a man not breathing", "person having a seizure", "child choking", "someone drowning",
    "a weapon on the table", "a firearm on the floor",
]
NEW_WARNING = [
    "uneven floor ahead", "uneven ground near the door", "a pothole", "a step down into the hall",
    "a curb", "the kerb edge", "icy patch", "ice on the floor", "oil on the floor", "grease near the machine",
    "glass shards", "nails on the floor", "barbed wire fence", "a ladder against the wall",
    "a gas cylinder", "propane tank", "hot surface warning",
]


@pytest.mark.parametrize("desc", NEW_CRITICAL)
def test_new_critical_keywords(desc):
    e = make(new)
    d = e.process_scene(scene(new, "object", desc), POSE_NEW, 1.0)
    assert d.decision_type is new.DecisionType.ALERT and d.alert_level == "CRITICAL", (desc, d)


@pytest.mark.parametrize("desc", NEW_WARNING)
def test_new_warning_keywords(desc):
    e = make(new)
    d = e.process_scene(scene(new, "object", desc), POSE_NEW, 1.0)
    assert d.decision_type is new.DecisionType.ALERT and d.alert_level == "WARNING", (desc, d)


@pytest.mark.parametrize("label,level", [("gun", "CRITICAL"), ("firearm", "CRITICAL"), ("weapon", "CRITICAL"),
                                         ("ladder", "WARNING"), ("gas cylinder", "WARNING"), ("pothole", "WARNING")])
def test_new_classes(label, level):
    e = make(new)
    d = e.process_scene(scene(new, label), POSE_NEW, 1.0)
    assert d.decision_type is new.DecisionType.ALERT and d.alert_level == level


def test_new_critical_cancels_active_goal():
    e = make(new)
    d = e.process_scene(scene(new, "person", dist=3.0, oid="p1"), POSE_NEW, 1.0)
    assert d.decision_type is new.DecisionType.INVESTIGATE
    d = e.process_scene(scene(new, "object", "strong gas smell", oid="h1"), POSE_NEW, 2.0)
    assert d.decision_type is new.DecisionType.ALERT and d.cancel_navigation


def test_new_warning_does_not_cancel_goal():
    e = make(new)
    e.process_scene(scene(new, "person", dist=3.0, oid="p1"), POSE_NEW, 1.0)
    d = e.process_scene(scene(new, "object", "a ladder against the wall", oid="w1"), POSE_NEW, 2.0)
    assert d.alert_level == "WARNING" and not d.cancel_navigation


@pytest.mark.parametrize("desc", [
    "no gas leak detected", "not trapped", "without any acid", "free of grease",
    "ice cream on the table", "a glue gun on the desk", "a curtain", "acidic? no: a lemon",  # look-alikes
    "a person sitting on a chair reading",
])
def test_negations_and_lookalikes_do_not_alert(desc):
    e = make(new)
    d = e.process_scene(scene(new, "object", desc), POSE_NEW, 1.0)
    assert d.decision_type is not new.DecisionType.ALERT, (desc, d)


# ------------------------------------------- equivalence with the 29 Nov engine
CORPUS = [
    ("person", "a man standing near the door", 3.0),
    ("person", "a woman lying on the floor", 2.0),
    ("person", "person sitting on the floor", 2.0),
    ("door", "a wooden door", 2.5),
    ("chair", "an office chair", 1.0),
    ("table", "a table with a laptop", 0.6),
    ("obstacle", "a box in the corridor", 1.8),
    ("object", "fire extinguisher on the wall", 2.0),
    ("object", "smoke coming out of the bin", 2.0),
    ("object", "water on the floor near the sink", 2.0),
    ("object", "loose cable across the path", 1.5),
    ("object", "no smoke visible", 2.0),
    ("object", "broken glass near the window", 2.0),
    ("knife", "", 2.0),
    ("fire", "", 4.0),
    ("object", "emergency exit sign", 2.0),
    ("object", "stairs going down", 2.0),
    ("cup", "a coffee cup", 0.5),
    ("person", "worker injured and bleeding", 3.0),
    ("object", "unknown thing", 6.0),
]


def _run(mod):
    e = make(mod)
    pose = mod.Pose2D(0.0, 0.0, 0.0)
    out = []
    t = 1.0
    for i, (label, desc, dist) in enumerate(CORPUS):
        o = mod.SemanticObject(f"id{i}", label, 0.8, dist, desc, "", None, 0.1 * (i % 5 - 2))
        d = e.process_scene(mod.SemanticScene([o], ""), pose, t)
        out.append((d.decision_type.value, d.alert_level, d.object_id, round(d.priority, 3),
                    d.cancel_navigation, d.reason, None if d.target_pose is None else
                    (round(d.target_pose.x, 4), round(d.target_pose.y, 4))))
        if d.decision_type.value in ("INVESTIGATE", "REPLAN"):
            r = e.process_nav_result(mod.NavResult(i % 3 == 0, "SUCCEEDED" if i % 3 == 0 else "FAILED", None), t + 0.5)
            out.append(None if r is None else (r.decision_type.value, r.reason))
        t += 7.0
    return out


def test_identical_decisions_on_old_vocabulary():
    assert _run(new) == _run(old)
