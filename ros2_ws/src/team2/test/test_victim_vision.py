"""Unit tests for team2/victim_vision.py (pure numpy, no ROS needed).

Run:  cd ros2_ws/src/team2 && python3 -m pytest test/test_victim_vision.py -q
"""
import math

import numpy as np

from team2.victim_vision import (CAM_X, CAM_Y, Confirmation, box_depth, project_to_map,
                                 restore_box)


def _rot_ccw(u, v, w):       # original pixel -> pixel in cv2.ROTATE_90_COUNTERCLOCKWISE view
    return v, w - 1 - u


def _rot_cw(u, v, h):        # original pixel -> pixel in cv2.ROTATE_90_CLOCKWISE view
    return h - 1 - v, u


def test_restore_box_identity():
    assert restore_box((10, 20, 30, 40), 0, 640, 480) == (10, 20, 30, 40)


def test_restore_box_rotations_roundtrip():
    w, h = 640, 480
    x1, y1, x2, y2 = 100, 50, 220, 300           # box in the original image
    # CCW view: corners map to a box in a (h x w) image
    a, b = _rot_ccw(x1, y1, w), _rot_ccw(x2, y2, w)
    box = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]) + 1, max(a[1], b[1]) + 1)
    r = restore_box(box, 90, w, h)
    assert all(abs(p - q) <= 1 for p, q in zip(r, (x1, y1, x2, y2))), r
    a, b = _rot_cw(x1, y1, h), _rot_cw(x2, y2, h)
    box = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]) + 1, max(a[1], b[1]) + 1)
    r = restore_box(box, -90, w, h)
    assert all(abs(p - q) <= 1 for p, q in zip(r, (x1, y1, x2, y2))), r


def test_box_depth_prefers_person_over_background():
    d = np.full((480, 640), 6.0, np.float32)      # wall 6 m away
    d[100:400, 280:360] = 2.5                       # person 2.5 m away
    d[0:10, :] = np.inf                             # invalid rows
    assert abs(box_depth(d, (260, 90, 380, 410)) - 2.5) < 0.05


def test_box_depth_none_without_valid_pixels():
    d = np.full((480, 640), np.nan, np.float32)
    assert box_depth(d, (100, 100, 200, 300)) is None


def test_project_straight_ahead_and_rotated():
    x, y = project_to_map(1.0, 2.0, 0.0, 320.0, 3.0, 554.0, 320.0)
    assert math.isclose(x, 1.0 + CAM_X + 3.0, abs_tol=1e-6) and math.isclose(y, 2.0 + CAM_Y, abs_tol=1e-6)
    x, y = project_to_map(0.0, 0.0, math.pi / 2, 320.0, 2.0, 554.0, 320.0)   # facing +y
    assert math.isclose(y, CAM_X + 2.0, abs_tol=1e-6) and math.isclose(x, -CAM_Y, abs_tol=1e-6)


def test_project_left_pixel_goes_left():
    _, y = project_to_map(0.0, 0.0, 0.0, 100.0, 2.0, 554.0, 320.0)   # u < cx  => left (+y)
    assert y > 0.5


def test_confirmation_needs_three_agreeing():
    c = Confirmation(need=3, radius=0.6)
    assert c.add(0.0, 1.0, 1.0) is None
    assert c.add(0.3, 1.1, 1.0) is None
    ok = c.add(0.6, 1.0, 1.1)
    assert ok is not None and abs(ok[0] - 1.033) < 0.01


def test_confirmation_resets_on_jump_and_gap():
    c = Confirmation(need=3, radius=0.6, max_gap_s=4.0)
    c.add(0.0, 0, 0)
    c.add(0.3, 0, 0)
    assert c.add(0.6, 5, 5) is None          # jump -> restart
    c.add(10.0, 5, 5)                        # gap -> restart
    assert c.add(10.3, 5, 5) is None
    assert c.add(10.6, 5, 5) == (5.0, 5.0)
