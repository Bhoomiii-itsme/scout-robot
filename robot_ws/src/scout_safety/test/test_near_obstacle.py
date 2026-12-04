"""Close-obstacle check (5 Dec 2026): straight ahead, lens height and above, as wide as the robot."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from scout_safety.safety_monitor import near_obstacle_metrics  # noqa: E402

H, W, FX, CX, CY = 480, 640, 600.0, 320.0, 240.0
ARGS = dict(fx=FX, cx=CX, cy=CY, half_width=0.12, near_m=0.40)


def room(dist=2.5):
    """Open room: a wall dist m away above the horizon, floor below it."""
    img = np.full((H, W), dist, dtype=np.float32)
    for v in range(int(CY) + 1, H):
        img[v, :] = min(dist, 0.2095 * FX / (v - CY))
    return img


def verdict(img):
    near, valid, n = near_obstacle_metrics(img, **ARGS)
    return near >= 0.05 or valid < 0.25, near, valid, n


def test_open_room_is_clear():
    assert not verdict(room())[0]


def test_board_at_30cm_stops():
    img = room(); img[:, 250:400] = 0.30
    assert verdict(img)[0]


def test_blanked_view_too_close_to_measure_stops():
    img = room(); img[:300, 150:500] = 0.0          # L515 returns nothing under ~0.25 m
    stop, near, valid, n = verdict(img)
    assert stop and valid < 0.25


def test_overhang_above_lens_stops():
    img = room(); img[:120, 200:440] = 0.32          # bed frame: only the top of the image is near
    assert verdict(img)[0]


def test_near_floor_below_the_region_does_not_stop():
    img = room(); img[300:, :] = 0.25                 # close floor rows, well below lens height
    assert not verdict(img)[0]


def test_wall_at_60cm_is_not_yet_a_stop():
    assert not verdict(room(0.60))[0]


def test_object_beside_the_path_is_ignored():
    img = room(); img[:, 0:60] = 0.20                 # far left edge, outside the robot's width
    assert not verdict(img)[0]
