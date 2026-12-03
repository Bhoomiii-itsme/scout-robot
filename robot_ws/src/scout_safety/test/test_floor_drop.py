"""Floor-drop geometry on synthetic L515-like depth images (needs numpy + rclpy importable)."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from scout_safety.safety_monitor import floor_drop_metrics  # noqa: E402

FX = FY = 600.0
CX, CY = 320.0, 240.0
H = 0.1095
ARGS = dict(fx=FX, fy=FY, cx=CX, cy=CY, cam_h=H, half_width=0.12, z_min=0.35, z_max=0.9, drop_ratio=0.5)


def floor_image(noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    img = np.zeros((480, 640), np.float32)
    for v in range(241, 480):
        img[v, :] = H * FY / (v - CY)
    img += rng.normal(0, noise, img.shape).astype(np.float32) * img
    img[:241, :] = 3.0      # walls far away above the horizon
    return img


def test_flat_floor_is_ok():
    drop, invalid, n = floor_drop_metrics(floor_image(noise=0.03), **ARGS)
    assert n > 100 and drop < 0.05 and invalid < 0.05


def test_stairs_down_is_drop():
    img = floor_image()
    img[300:480, :] = np.maximum(img[300:480, :], 0)  # near floor ok ...
    img[241:400, :] = 2.5                              # ... but beyond ~0.4 m the floor falls away
    drop, invalid, n = floor_drop_metrics(img, **ARGS)
    assert drop > 0.3


def test_void_no_return_is_invalid():
    img = floor_image()
    img[241:480, :] = 0.0   # edge across the whole path: no return at all
    drop, invalid, n = floor_drop_metrics(img, **ARGS)
    assert invalid > 0.85


def test_obstacle_closer_is_not_a_drop():
    img = floor_image()
    img[241:480, 250:390] = 0.30    # box in front
    drop, invalid, n = floor_drop_metrics(img, **ARGS)
    assert drop < 0.05 and invalid < 0.05


def test_lifted_robot_sees_floor_too_far():
    """Robot on blocks: floor is ~10 cm lower than expected -> reads deeper (drop)."""
    img = np.zeros((480, 640), np.float32)
    for v in range(241, 480):
        img[v, :] = (H + 0.10) * FY / (v - CY)
    drop, invalid, n = floor_drop_metrics(img, **ARGS)
    assert drop > 0.3
