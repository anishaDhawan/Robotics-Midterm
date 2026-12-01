#!/usr/bin/env python3
"""Single source of truth for mission progress.

Subscribes: /victim_report, /victim_confirmed   Publishes: /mission_status (String JSON, latched, ~1 Hz + on change)

state: searching -> victim_found -> complete | timeout
Optional ground truth: -p victim_truth:="[x, y]" additionally reports each robot's real distance to the victim
(world frame) and then declares success only when BOTH are within success_radius (default 2.0 m).
Exits when finished if shutdown_on_finish is true (the launch file can then shut everything down).
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class MissionMonitor(Node):
    def __init__(self):
        super().__init__('mission_monitor')
        self.declare_parameter('robots', ['waffle1', 'waffle2'])
        self.declare_parameter('timeout_s', 300.0)
        self.declare_parameter('success_radius', 2.0)
        self.declare_parameter('victim_truth', [0.0])        # [x, y] in world/map frame; empty/len!=2 = unused
        self.declare_parameter('shutdown_on_finish', False)
        self.robots = list(self.get_parameter('robots').value)
        self.timeout = self.get_parameter('timeout_s').value
        self.radius = self.get_parameter('success_radius').value
        t = list(self.get_parameter('victim_truth').value)
        self.truth = (t[0], t[1]) if len(t) == 2 else None
        self.shutdown_on_finish = self.get_parameter('shutdown_on_finish').value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(String, '/mission_status', LATCHED)
        self.create_subscription(String, '/victim_report', self.on_report, LATCHED)
        self.create_subscription(String, '/victim_confirmed', self.on_confirmed, LATCHED)

        self.t0 = None
        self.state = 'searching'
        self.first_report = None      # {t, by, x, y}
        self.last_report = None
        self.confirmed = {}           # robot -> elapsed s
        self.finished = False
        self.result = None
        self.create_timer(1.0, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def elapsed(self):
        return 0.0 if self.t0 is None else self.now() - self.t0

    def on_report(self, msg):
        if self.t0 is None:
            return
        try:
            r = json.loads(msg.data)
        except Exception:
            return
        self.last_report = {'by': r['robot'], 'x': r['x'], 'y': r['y'], 'dist': r['dist']}
        if self.first_report is None:
            self.first_report = dict(self.last_report, t=self.elapsed())
            self.state = 'victim_found'
            self.get_logger().info(f"VICTIM FOUND by {r['robot']} at t={self.elapsed():.1f}s, "
                                   f"estimate ({r['x']:.2f}, {r['y']:.2f})")
            self.publish()

    def on_confirmed(self, msg):
        if self.t0 is None or msg.data in self.confirmed:
            return
        self.confirmed[msg.data] = self.elapsed()
        self.get_logger().info(f'{msg.data} confirmed at t={self.elapsed():.1f}s')
        self.publish()

    def truth_distances(self):
        if self.truth is None:
            return None
        out = {}
        for r in self.robots:
            try:
                tr = self.tf_buffer.lookup_transform('map', f'{r}/base_link', Time()).transform.translation
                out[r] = round(math.hypot(tr.x - self.truth[0], tr.y - self.truth[1]), 2)
            except Exception:
                out[r] = None
        return out

    def publish(self):
        d = self.truth_distances()
        status = {
            'state': self.state,
            'elapsed_s': round(self.elapsed(), 1),
            'success': self.result,
            'finder': self.first_report['by'] if self.first_report else None,
            'found_at_s': round(self.first_report['t'], 1) if self.first_report else None,
            'vic_estimate': ({'x': self.last_report['x'], 'y': self.last_report['y']}
                                if self.last_report else None),
            'confirm': {k: round(v, 1) for k, v in self.confirmed.items()},
            'true_distances_m': d,
        }
        self.pub.publish(String(data=json.dumps(status)))

    def tick(self):
        if self.finished:
            return
        if self.t0 is None:
            if self.now() > 0:
                self.t0 = self.now()
            return
        d = self.truth_distances()
        if d is not None:      # real success criterion
            ok = all(v is not None and v <= self.radius for v in d.values())
        else:                  # fall back to the robots' own confirmation
            ok = all(r in self.confirmed for r in self.robots)
        if ok and self.first_report is not None:
            self.finish('complete', True)
        elif self.elapsed() > self.timeout:
            self.finish('timeout', False)
        else:
            self.publish()

    def finish(self, state, ok):
        self.state, self.result, self.finished = state, ok, True
        self.publish()
        if ok:
            self.get_logger().info(f'*** MISSION COMPLETE in {self.elapsed():.1f} s ***')
        else:
            self.get_logger().error(f'*** TIMEOUT after {self.elapsed():.1f} s ***')
        if self.shutdown_on_finish:
            self.create_timer(2.0, lambda: rclpy.shutdown())   # let the latched final status go out


def main():
    rclpy.init()
    n = MissionMonitor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            n.destroy_node()
        except Exception:
            pass


if __name__ == '__main__':
    main()
