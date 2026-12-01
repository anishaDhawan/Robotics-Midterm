#!/usr/bin/env python3
"""YOLOv8 person detector -> victim position in the shared 'map' frame (per robot, namespaced).

Improves on the midterm node: uses the pixel bearing (not just the robot heading), uses TF for the
map-frame pose, needs several consecutive hits, and keeps publishing so the estimate refines as the
robot gets closer.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from cv_bridge import CvBridge
import tf2_ros
from ultralytics import YOLO


class VictimDetector(Node):
    def __init__(self):
        super().__init__('victim_detector')
        self.ns = self.get_namespace().strip('/')
        self.declare_parameter('conf', 0.35)
        self.declare_parameter('person_height', 1.8)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('stride', 2)
        self.declare_parameter('model', 'yolov8n.pt')
        self.conf = self.get_parameter('conf').value
        self.H = self.get_parameter('person_height').value
        self.min_hits = self.get_parameter('min_hits').value
        self.max_range = self.get_parameter('max_range').value
        self.stride = self.get_parameter('stride').value

        self.model = YOLO(self.get_parameter('model').value)
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.K = None
        self.hits, self.frame = 0, 0

        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, '/victim_report', qos)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'{self.ns}: victim detector ready')

    def on_info(self, m):
        if self.K is None:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5])

    def on_image(self, msg):
        self.frame += 1
        if self.K is None or self.frame % self.stride:
            return
        try:
            t = self.tf_buffer.lookup_transform('map', f'{self.ns}/base_link', Time())
        except Exception:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        res = self.model(img, classes=[0], conf=self.conf, imgsz=416, verbose=False)[0]
        if len(res.boxes) == 0:
            self.hits = max(0, self.hits - 1)
            return
        box = max(res.boxes, key=lambda b: float((b.xyxy[0][2] - b.xyxy[0][0]) * (b.xyxy[0][3] - b.xyxy[0][1])))
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        self.hits += 1
        if self.hits < self.min_hits:
            return
        fx, fy, cx, _ = self.K
        dist = min(self.max_range, fy * self.H / max(1.0, (y2 - y1)))
        bearing = math.atan2(cx - 0.5 * (x1 + x2), fx)          # + = left of the optical axis
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        vx = t.transform.translation.x + dist * math.cos(yaw + bearing)
        vy = t.transform.translation.y + dist * math.sin(yaw + bearing)
        self.pub.publish(String(data=json.dumps(
            {'robot': self.ns, 'x': vx, 'y': vy, 'dist': dist, 'conf': float(box.conf[0])})))


def main():
    rclpy.init()
    n = VictimDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
