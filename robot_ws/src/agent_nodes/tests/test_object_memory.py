"""object_memory: size-aware "same object" radius, map-frame only, every new object stored (no ROS spin)."""
import json, os, sys, types
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from agent_nodes.object_memory import ObjectMemoryNode, same_radius


class Log:
    def info(self, *a, **k): pass
    warn = error = info


class FakeMemory:
    """Just enough of ObjectMemoryNode for remember() / on_new_objects(): locate() is stubbed."""
    def __init__(self, frame="map"):
        self.objects, self.K, self.frame, self.saved, self.published = [], (600.0, 320.0), frame, 0, 0
        self.params = {"merge_radius_m": 0.75, "max_objects": 5000}

    def g(self, n): return self.params[n]
    def get_logger(self): return Log()
    def save(self): self.saved += 1
    def publish(self): self.published += 1

    def locate(self, c):          # pretend the robot stands at the origin looking along +x
        if self.frame is None or not c.get("distance"):
            return None
        u = 0.5 * (c["box"][0] + c["box"][2])
        return self.frame, c["distance"], -(u - 320.0) * c["distance"] / 600.0


remember = ObjectMemoryNode.remember
on_new = ObjectMemoryNode.on_new_objects
FakeMemory.remember = remember


def obj(label, box, d, text=""):
    return {"text": text, "label": label, "distance": d, "box": box, "raw": ""}


def test_same_radius_grows_with_size():
    assert same_radius("bottle", 0.75, 0.08) == 0.75
    assert same_radius("bed", 0.75) == 1.5
    assert same_radius("chair", 0.75, 2.4) == 1.6          # 0.5 * width + 0.4 for a wide box
    assert same_radius("anything", 0.75, 10.0) == 2.0      # capped


def test_big_object_seen_from_another_angle_is_the_same():
    m = FakeMemory()
    assert remember(m, obj("bed", (100, 200, 500, 400), 2.0))
    # the box centre moved 1.2 m sideways: a 0.75 m radius made this a second bed before
    assert remember(m, obj("bed", (-260, 200, 140, 400), 2.0))
    assert len(m.objects) == 1 and m.objects[0]["count"] == 2


def test_small_object_elsewhere_is_new():
    m = FakeMemory()
    remember(m, obj("bottle", (300, 200, 340, 260), 1.0))
    remember(m, obj("bottle", (300, 200, 340, 260), 2.5))   # 1.5 m further away
    assert len(m.objects) == 2


def test_nothing_stored_without_map_frame():
    m = FakeMemory(frame=None)
    assert not remember(m, obj("chair", (300, 200, 400, 400), 1.5))
    assert m.objects == []


def test_every_new_object_of_one_check_is_stored():
    m = FakeMemory()
    msg = types.SimpleNamespace(data=json.dumps({"stamp": "1.0", "objects": [
        {"label": "person", "box": [100, 100, 160, 400], "distance": 3.0},
        {"label": "suitcase", "box": [500, 170, 640, 250], "distance": 2.3},
        {"label": "bed", "box": [400, 200, 640, 360], "distance": 2.7}]}))
    on_new(m, msg)
    assert sorted(o["label"] for o in m.objects) == ["bed", "person", "suitcase"]
    assert m.saved == 1 and m.published == 1
    on_new(m, msg)                                          # seen again: merged, not added
    assert len(m.objects) == 3 and all(o["count"] == 2 for o in m.objects)


def test_caption_text_kept_when_new_objects_has_none():
    m = FakeMemory()
    remember(m, obj("cup", (300, 200, 340, 260), 1.0, text="A white cup on a table."))
    remember(m, obj("cup", (300, 200, 340, 260), 1.0))
    assert m.objects[0]["caption"] == "A white cup on a table."
