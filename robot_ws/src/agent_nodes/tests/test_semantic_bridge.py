"""semantic_bridge helpers + the decision engine fed from real-format VLM captions (no ROS)."""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agent_nodes.semantic_bridge import IdTable, bearing, camera_point, parse
from agent_nodes.decision_engine import AgentMode, DecisionEngine, NavResult, Pose2D, SemanticObject, SemanticScene

CAP = "caption=A man standing in a room.; object=person box (300,100,340,400); distance_m=2.10; trigger=new:person"


def test_parse_object_caption():
    c = parse(CAP)
    assert c["label"] == "person" and c["distance"] == 2.1 and c["box"] == (300, 100, 340, 400)
    assert c["text"] == "A man standing in a room."


def test_parse_full_image_and_unknown_distance():
    c = parse("caption=Smoke fills the room.; object=full image (no detections); distance_m=unknown; trigger=request")
    assert c["label"] is None and c["text"] == "Smoke fills the room."
    c = parse("caption=x; object=cup box (1,2,3,4); distance_m=unknown; trigger=new:cup")
    assert c["distance"] is None
    assert parse("garbage") is None


def test_bearing_left_positive_and_camera_point():
    assert bearing((0, 0, 100, 10), fx=600.0, cx=320.0) > 0          # left of centre
    assert abs(bearing((310, 0, 330, 10), 600.0, 320.0)) < 1e-9
    x, y = camera_point(2.0, bearing((0, 0, 100, 10), 600.0, 320.0))
    assert x == 2.0 and abs(y - (270 / 600.0) * 2.0) < 1e-9          # same as object_memory's formula


def test_ids_follow_location():
    t = IdTable(0.75)
    a = t.resolve("chair", (1.0, 1.0))
    assert t.resolve("chair", (1.3, 1.2)) == a           # same place -> same object
    assert t.resolve("chair", (3.0, 1.0)) != a           # elsewhere -> new
    assert t.resolve("table", (1.0, 1.0)) != a           # other class -> new
    assert t.resolve("cup", None) == t.resolve("cup", None) == "cup:unplaced"
    t.clear()
    assert t.resolve("chair", (1.0, 1.0)) != a           # after Clear memory: new again


def _scene(label, xy, text, oid):
    return SemanticScene([SemanticObject(oid, label, None, 2.0, text, "", (xy[0], xy[1], 0.0))])


def test_engine_investigates_person_from_caption_then_not_again():
    e = DecisionEngine(mode=AgentMode.AUTONOMOUS_AGENT)
    ids = IdTable()
    pose = Pose2D(0, 0, 0)
    oid = ids.resolve("person", (2.0, 0.0))
    d = e.process_scene(_scene("person", (2.0, 0.0), "A man standing.", oid), pose, 1.0)
    assert d.decision_type.value == "INVESTIGATE" and abs(d.target_pose.x - 1.0) < 1e-6
    e.process_nav_result(NavResult(True, "SUCCEEDED"), 2.0)
    oid2 = ids.resolve("person", (2.2, 0.1))               # seen again at the same place
    assert oid2 == oid
    d = e.process_scene(_scene("person", (2.2, 0.1), "A man standing.", oid2), pose, 3.0)
    assert d.decision_type.value == "IDLE"


def test_engine_alerts_on_fire_caption_and_scene_summary():
    e = DecisionEngine(mode=AgentMode.AUTONOMOUS_AGENT)
    d = e.process_scene(_scene("oven", (1.0, 0.0), "An oven on fire in a kitchen.", "oven-1"), Pose2D(0, 0, 0), 1.0)
    assert d.decision_type.value == "ALERT" and d.alert_level == "CRITICAL"
    d = e.process_scene(SemanticScene([], "Smoke fills the room."), Pose2D(0, 0, 0), 10.0)
    assert d.decision_type.value == "ALERT" and d.alert_level == "CRITICAL"


def test_knife_is_warning_not_investigated():
    e = DecisionEngine(mode=AgentMode.AUTONOMOUS_AGENT)
    d = e.process_scene(_scene("knife", (1.5, 0.0), "A knife on a table.", "knife-1"), Pose2D(0, 0, 0), 1.0)
    assert d.decision_type.value == "ALERT" and d.alert_level == "WARNING"


def test_caption_with_frame_stamp_still_parses():
    from agent_nodes.semantic_bridge import STAMP_RE, parse
    s = ("caption=a chair; object=chair box (10,20,30,40); distance_m=1.50; trigger=new:chair; "
         "stamp=1796350000.123456789")
    c = parse(s)
    assert c["label"] == "chair" and abs(c["distance"] - 1.5) < 1e-9
    assert STAMP_RE.search(s).group("s") == "1796350000.123456789"
