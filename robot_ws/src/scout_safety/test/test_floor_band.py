"""Glossy-floor-proof floor check (5 Dec 2026), on synthetic images with Scout's real camera geometry."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from scout_safety.safety_monitor import floor_band_assess, floor_z  # noqa: E402

FX = FY = 600.0
CX, CY = 320.0, 240.0
CAM_H = 0.2095                      # lens above the floor
PITCH = math.radians(5.9)           # nose up, measured 4 Dec 2026
ARGS = dict(fx=FX, fy=FY, cx=CX, cy=CY, cam_h=CAM_H, half_width=0.12, z_min=0.35, z_max=1.2, drop_ratio=0.5,
            pitch_up=PITCH)


def floor_image(noise=0.0, seed=0, drop_from_v=None, far=2.5):
    rng = np.random.default_rng(seed)
    img = np.full((480, 640), 3.0, np.float32)          # walls far away above the floor
    for v in range(241, 480):
        z = floor_z(v, FY, CY, CAM_H, PITCH)
        if z is not None:
            img[v, :] = z
    if drop_from_v is not None:
        img[241:drop_from_v, :] = far                      # beyond the edge the floor falls away
    img *= (1 + rng.normal(0, noise, img.shape)).astype(np.float32)
    return img


def test_flat_floor_is_ok():
    r = floor_band_assess(floor_image(noise=0.03), **ARGS)
    assert r['verdict'] == 'ok', r


def test_glossy_tile_no_return_is_never_a_drop():
    img = floor_image(noise=0.03)
    rng = np.random.default_rng(1)
    img[241:, :][rng.random(img[241:, :].shape) < 0.8] = 0.0     # 80 % of the floor returns nothing
    r = floor_band_assess(img, **ARGS)
    assert r['verdict'] in ('uncheckable', 'ok'), r


def test_floor_with_no_return_at_all_is_uncheckable_not_drop():
    img = floor_image(); img[241:, :] = 0.0
    assert floor_band_assess(img, **ARGS)['verdict'] == 'uncheckable'


def test_stairs_down_across_the_path_is_a_drop():
    img = floor_image(noise=0.02, drop_from_v=470)
    assert floor_band_assess(img, **ARGS)['verdict'] == 'drop'


def test_scattered_far_speckle_is_not_a_drop():
    img = floor_image(noise=0.02)
    band = img[241:, :]
    for c in range(0, 640, 80):                              # thin bad columns, far apart (multipath streaks)
        band[:, c:c + 6] = 2.5
    assert floor_band_assess(img, **ARGS)['verdict'] == 'ok'


def test_box_in_front_is_not_a_drop():
    img = floor_image(); img[241:, 250:390] = 0.5
    assert floor_band_assess(img, **ARGS)['verdict'] != 'drop'


def test_band_reports_the_floor_it_really_sees():
    r = floor_band_assess(floor_image(), **ARGS)
    nearest, farthest = r['z_seen']
    # 21 cm high, 5.9 deg nose up, +-21.8 deg view: the nearest visible floor is ~0.7 m away, not 0.35 m
    assert 0.6 < nearest < 0.85 and farthest <= 1.2


def test_band_outside_the_image_is_uncheckable():
    r = floor_band_assess(floor_image(), **dict(ARGS, z_min=0.35, z_max=0.6))
    assert r['verdict'] == 'uncheckable'
