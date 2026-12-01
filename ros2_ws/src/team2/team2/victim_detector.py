#!/usr/bin/env python3
"""YOLOv8 + RGB-D victim detector (one per robot, run inside the robot namespace).

Pipeline (per processed frame, throttled to `rate_hz`):
  1. YOLO 'person' detection on the colour image; if nothing is found upright, retry on the image
     rotated +/-90 deg (finds people sitting / lying / "dead on the floor").
  2. Range from the DEPTH image inside the box (falls back to box-height if no depth is available).
  3. Pixel bearing + range + robot pose (TF map -> <ns>/base_footprint) -> victim (x, y) in 'map'.
  4. Only after `min_hits` consecutive estimates agree (Confirmation) is the location published.

Publishes
  /victim_report             std_msgs/String JSON {robot, x, y, dist, conf}   (latched, shared by both robots)
  <ns>/victim_location       geometry_msgs/PointStamped in 'map'               (for RViz / debugging)
"""
import json
import math
import os

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
import tf2_ros
from ultralytics import YOLO

from team2.victim_vision import (Confirmation, box_depth, height_range, project_to_map,
                                 restore_box)

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
VIEWS = ((0, None), (90, cv2.ROTATE_90_COUNTERCLOCKWISE), (-90, cv2.ROTATE_90_CLOCKWISE))


def default_model_path():
    try:
        p = os.path.join(get_package_share_directory('team2'), 'models', 'yolov8n.pt')
        if os.path.exists(p):
            return p
    except Exception:
        pass
    return 'yolov8n.pt'          # ultralytics downloads it on first use


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class VictimDetector(Node):
    def __init__(self):
        super().__init__('victim_detector')
        self.ns = self.get_namespace().strip('/')
        self.declare_parameter('model', '')
        self.declare_parameter('conf', 0.40)
        self.declare_parameter('rate_hz', 4.0)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('max_range', 7.0)
        self.declare_parameter('imgsz', 416)
        p = self.get_parameter
        self.conf = p('conf').value
        self.period = 1.0 / max(0.5, p('rate_hz').value)
        self.max_range = p('max_range').value
        self.imgsz = p('imgsz').value
        self.confirm = Confirmation(need=p('min_hits').value)

        model_path = p('model').value or default_model_path()
        self.model = YOLO(model_path)
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.K = None                 # (fx, fy, cx, cy)
        self.depth = None             # (stamp_s, np.ndarray in metres)
        self.last_run = 0.0
        self.warned_no_depth = False

        self.report_pub = self.create_publisher(String, '/victim_report', LATCHED)
        self.loc_pub = self.create_publisher(PointStamped, 'victim_location', LATCHED)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'{self.ns}: victim detector ready (model={model_path})')

    # ------------------------------------------------------------------ inputs
    def on_info(self, m):
        if self.K is None:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_depth(self, msg):
        d = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
        d = d.astype(np.float32) * (0.001 if msg.encoding == '16UC1' else 1.0)
        self.depth = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, d)

    def robot_pose(self, stamp):
        frame = f'{self.ns}/base_footprint'
        t = Time.from_msg(stamp)
        when = t if self.tf_buffer.can_transform('map', frame, t) else Time()
        try:
            tr = self.tf_buffer.lookup_transform('map', frame, when)
        except Exception:
            return None
        return tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation)

    # ------------------------------------------------------------------ detection
    def detect(self, img):
        """Best person box in ORIGINAL image coordinates: (x1, y1, x2, y2, conf, rotation) or None."""
        h, w = img.shape[:2]
        for rot, code in VIEWS:
            view = img if code is None else cv2.rotate(img, code)
            res = self.model(view, classes=[0], conf=self.conf, imgsz=self.imgsz, verbose=False)[0]
            if len(res.boxes) == 0:
                continue
            b = max(res.boxes, key=lambda b: float(b.conf[0]))
            x1, y1, x2, y2 = restore_box(b.xyxy[0].tolist(), rot, w, h)
            return x1, y1, x2, y2, float(b.conf[0]), rot
        return None

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.K is None or now - self.last_run < self.period:
            return
        self.last_run = now
        pose = self.robot_pose(msg.header.stamp)
        if pose is None:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        det = self.detect(img)
        if det is None:
            return
        x1, y1, x2, y2, conf, rot = det
        fx, fy, cx, _ = self.K

        rng = None
        img_t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.depth is not None and abs(self.depth[0] - img_t) < 0.3 \
                and self.depth[1].shape[:2] == img.shape[:2]:
            rng = box_depth(self.depth[1], (x1, y1, x2, y2))
        if rng is None:
            if self.depth is None and not self.warned_no_depth:
                self.warned_no_depth = True
                self.get_logger().warn('no depth image -> using box-height range (less accurate)')
            if rot != 0:
                return                 # height trick is meaningless for a lying person
            rng = height_range(y2 - y1, fy)
        if rng > self.max_range:
            return

        vx, vy = project_to_map(*pose, 0.5 * (x1 + x2), rng, fx, cx)
        ok = self.confirm.add(img_t, vx, vy)
        if ok is None:
            return
        vx, vy = ok
        self.report_pub.publish(String(data=json.dumps(
            {'robot': self.ns, 'x': vx, 'y': vy, 'dist': rng, 'conf': conf})))
        p = PointStamped()
        p.header.frame_id, p.header.stamp = 'map', msg.header.stamp
        p.point.x, p.point.y = vx, vy
        self.loc_pub.publish(p)
        self.get_logger().info(f'victim at ({vx:.2f}, {vy:.2f})  range {rng:.2f} m  view {rot} deg',
                               throttle_duration_sec=2.0)


def main():
    rclpy.init()
    n = VictimDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
