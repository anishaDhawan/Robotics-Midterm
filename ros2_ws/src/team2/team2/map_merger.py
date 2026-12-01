#!/usr/bin/env python3
"""Merge /waffle1/map and /waffle2/map into one global /map (frame 'map').

Both robots spawn at known poses (yaw 0) and each SLAM map frame starts at the robot's spawn pose,
so merging is an exact translation by the spawn offset -- no feature matching needed.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class MapMerger(Node):
    def __init__(self):
        super().__init__('map_merger')
        self.declare_parameter('robots', ['waffle1', 'waffle2'])
        self.declare_parameter('waffle1_spawn', [-4.5, 3.5])
        self.declare_parameter('waffle2_spawn', [-4.0, 1.8])
        self.declare_parameter('size_m', 24.0)   # centred on world origin; must cover the whole house
        self.declare_parameter('resolution', 0.05)
        self.res = self.get_parameter('resolution').value
        size = self.get_parameter('size_m').value
        self.N = int(size / self.res)
        self.org = -size / 2.0
        self.maps, self.spawn = {}, {}
        for r in self.get_parameter('robots').value:
            self.spawn[r] = self.get_parameter(f'{r}_spawn').value
            self.create_subscription(OccupancyGrid, f'/{r}/map',
                                     lambda m, r=r: self.maps.__setitem__(r, m), LATCHED)
        self.pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        self.create_timer(1.0, self.merge)

    def merge(self):
        if not self.maps:
            return
        out = np.full((self.N, self.N), -1, dtype=np.int8)
        for r, m in self.maps.items():
            h, w = m.info.height, m.info.width
            g = np.array(m.data, dtype=np.int8).reshape(h, w)
            c0 = int(round((m.info.origin.position.x + self.spawn[r][0] - self.org) / self.res))
            r0 = int(round((m.info.origin.position.y + self.spawn[r][1] - self.org) / self.res))
            rs, cs = max(0, -r0), max(0, -c0)
            re, ce = min(h, self.N - r0), min(w, self.N - c0)
            if re <= rs or ce <= cs:
                continue
            src = g[rs:re, cs:ce]
            dst = out[r0 + rs:r0 + re, c0 + cs:c0 + ce]
            out[r0 + rs:r0 + re, c0 + cs:c0 + ce] = np.where(
                src == -1, dst, np.where(dst == -1, src, np.maximum(dst, src)))   # occupied wins
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.res
        msg.info.width = msg.info.height = self.N
        msg.info.origin.position.x = msg.info.origin.position.y = self.org
        msg.info.origin.orientation.w = 1.0
        msg.data = out.flatten().tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    n = MapMerger()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()