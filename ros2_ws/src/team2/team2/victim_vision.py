"""Pure-numpy helpers for victim localisation (no ROS imports -> unit-testable anywhere).

Ported/simplified from the RGB-D work on the `olive-rgbd-human-location` branch:
  * rotate the image +/-90 deg so YOLO can also find people LYING on the floor,
  * read the person's distance from the DEPTH image instead of guessing it from box height,
  * only trust a location after several frames agree (Confirmation).
"""
import math

import numpy as np

# Waffle camera_rgb_frame position relative to base_footprint (turtlebot3_waffle/model.sdf):
# camera_joint (0.064, -0.065) + camera_rgb_joint (0.005, 0.018)  -> (0.069, -0.047)
CAM_X, CAM_Y = 0.069, -0.047


def restore_box(box, rotation, width, height):
    """Map a box (x1, y1, x2, y2) found in a rotated view back to the ORIGINAL image.

    rotation =  90 : view was cv2.ROTATE_90_COUNTERCLOCKWISE
    rotation = -90 : view was cv2.ROTATE_90_CLOCKWISE
    width/height are of the ORIGINAL image.  (Same convention as olive-rgbd geometry.py.)
    """
    x1, y1, x2, y2 = box
    if rotation == 90:
        x1, y1, x2, y2 = width - y2, x1, width - y1, x2
    elif rotation == -90:
        x1, y1, x2, y2 = y1, height - x2, y2, height - x1
    elif rotation != 0:
        raise ValueError('rotation must be 0, 90 or -90')
    x1, x2 = sorted((max(0.0, min(width, x1)), max(0.0, min(width, x2))))
    y1, y2 = sorted((max(0.0, min(height, y1)), max(0.0, min(height, y2))))
    return x1, y1, x2, y2


def box_depth(depth, box, min_d=0.15, max_d=8.0, min_pixels=20):
    """Robust distance (m, along the optical axis) to the person inside `box`, or None.

    Uses the inner part of the box (edges are mostly background), then takes the NEAR cluster:
    the person is normally the closest large thing inside their own bounding box.
    """
    h, w = depth.shape[:2]
    x1, y1, x2, y2 = box
    bw, bh = x2 - x1, y2 - y1
    c1, c2 = int(max(0, x1 + 0.25 * bw)), int(min(w, x2 - 0.25 * bw))
    r1, r2 = int(max(0, y1 + 0.15 * bh)), int(min(h, y2 - 0.15 * bh))
    if c2 <= c1 or r2 <= r1:
        return None
    patch = depth[r1:r2, c1:c2].astype(np.float32).ravel()
    patch = patch[np.isfinite(patch) & (patch > min_d) & (patch < max_d)]
    if patch.size < min_pixels:
        return None
    near = np.percentile(patch, 30)
    cluster = patch[np.abs(patch - near) < 0.5]
    return float(np.median(cluster))


def height_range(box_h_px, fy, person_height=1.7):
    """Fallback range from apparent box height (only valid for a standing person)."""
    return fy * person_height / max(1.0, box_h_px)


def project_to_map(robot_x, robot_y, robot_yaw, u, depth_m, fx, cx):
    """Pixel column u at optical depth depth_m -> (x, y) in the map frame.

    Camera optical axis = robot forward. Lateral offset (left +) = -(u - cx) * d / fx.
    """
    fwd = CAM_X + depth_m
    left = CAM_Y - (u - cx) * depth_m / fx
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return robot_x + c * fwd - s * left, robot_y + s * fwd + c * left


class Confirmation:
    """Accept a location once `need` consecutive estimates (each <= max_gap_s apart) lie within `radius`."""

    def __init__(self, need=3, radius=0.6, max_gap_s=4.0):
        self.need, self.radius, self.max_gap = need, radius, max_gap_s
        self.hist = []                     # [(t, x, y)]

    def reset(self):
        self.hist = []

    def add(self, t, x, y):
        """Returns the averaged (x, y) when confirmed, else None."""
        if self.hist and (t - self.hist[-1][0] > self.max_gap
                          or math.hypot(x - self.hist[-1][1], y - self.hist[-1][2]) > self.radius):
            self.reset()
        self.hist.append((t, x, y))
        self.hist = self.hist[-self.need:]
        if len(self.hist) < self.need:
            return None
        pts = np.array([(px, py) for _, px, py in self.hist])
        centre = pts.mean(axis=0)
        if np.max(np.linalg.norm(pts - centre, axis=1)) > self.radius:
            return None
        return float(centre[0]), float(centre[1])
