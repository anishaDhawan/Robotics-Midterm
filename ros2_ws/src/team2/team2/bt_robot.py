#!/usr/bin/env python3
"""Behavior-tree brain for ONE TurtleBot3 (py_trees_ros). Launch once per robot inside its namespace.

Both robots run the SAME tree; they only differ in namespace / `other_ns`. They never share a
blackboard: everything between robots goes over ROS topics (/victim_report, /victim_confirmed,
/<ns>/exploration_goal), exactly like the BT-Playground assignment.

  Root  [Selector, reactive: re-checked every tick, higher branch pre-empts lower]
  |-- MissionComplete [Sequence]
  |     |-- BothConfirmed?                 /victim_confirmed has both robot names
  |     `-- Stop                           zero velocity, RUNNING
  |-- ConfirmVictim [Sequence]             (the "call the other robot" behaviour)
  |     |-- VictimKnown?                   any robot published /victim_report
  |     `-- ApproachOrHold [Selector]
  |           |-- AtVictim [Sequence]
  |           |     |-- WithinRange?       <= confirm_range of the estimate (latched)
  |           |     `-- HoldAndBroadcast   publish /victim_confirmed, rate-limited to 1 Hz (cooldown)
  |           `-- NavigateToVictim         Nav2 goal at a standoff point; per-attempt deadline, retries
  |                                        from other angles
  `-- Search [Selector]
        |-- Timeout(45 s)
        |     `-- ExploreFrontier          best frontier on the MERGED map, avoiding the other robot's goal
        `-- SpinScan                       no map / no frontier yet: rotate (also lets the camera look around)

`render_bt` (ros2 run team2 render_bt) writes the picture of this tree to docs/.
"""
import json
import math

import numpy as np
from scipy import ndimage

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time

import py_trees
import py_trees_ros
from py_trees.common import Status, Access

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
import tf2_ros

LATCHED = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
FAR = 1.0e6


# --------------------------------------------------------------------------- #
# Shared context (ROS handles used by behaviours)
# --------------------------------------------------------------------------- #
class Ctx:
    def __init__(self, node, ns, other, confirm_range, standoff):
        self.node, self.ns, self.other = node, ns, other
        self.confirm_range, self.standoff = confirm_range, standoff
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, node)
        self.goal_pub = node.create_publisher(PointStamped, f'/{ns}/exploration_goal', 10)
        self.confirm_pub = node.create_publisher(String, '/victim_confirmed', LATCHED)
        self.cmd_pub = node.create_publisher(Twist, 'cmd_vel', 10)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def pose_of(self, ns):
        """(x, y, yaw) of robot `ns` in the shared 'map' frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', f'{ns}/base_link', Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def to_local(self, x, y, yaw):
        """Shared 'map' pose -> this robot's own '<ns>/map' frame."""
        t = self.tf_buffer.lookup_transform(f'{self.ns}/map', 'map', Time())
        q = t.transform.rotation
        d = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(d), math.sin(d)
        return (c * x - s * y + t.transform.translation.x,
                s * x + c * y + t.transform.translation.y, yaw + d)

    def publish_goal(self, xy):
        m = PointStamped()
        m.header.frame_id = 'map'
        m.point.x, m.point.y = (FAR, FAR) if xy is None else xy
        self.goal_pub.publish(m)


# --------------------------------------------------------------------------- #
# Frontier detection (vectorised)
# --------------------------------------------------------------------------- #
def compute_frontiers(msg, min_cells=8, wall_clearance_cells=5):
    h, w, res = msg.info.height, msg.info.width, msg.info.resolution
    ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
    g = np.array(msg.data, dtype=np.int8).reshape(h, w)
    free, unk, occ = g == 0, g == -1, g > 50
    pad = np.pad(unk, 1, constant_values=False)
    nb = np.zeros_like(unk)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            if dr or dc:
                nb |= pad[1 + dr:1 + dr + h, 1 + dc:1 + dc + w]
    fr = free & nb & ~ndimage.binary_dilation(occ, iterations=wall_clearance_cells)
    lab, n = ndimage.label(fr, structure=np.ones((3, 3)))
    if n == 0:
        return []
    ids = range(1, n + 1)
    sizes = ndimage.sum(fr, lab, ids)
    coms = ndimage.center_of_mass(fr, lab, ids)
    out = []
    for i, (size, (r, c)) in enumerate(zip(sizes, coms), start=1):
        if size < min_cells:
            continue
        r, c = int(round(r)), int(round(c))
        if not fr[r, c]:                      # snap centroid onto the frontier itself
            idx = np.argwhere(lab == i)
            r, c = idx[np.argmin(((idx - [r, c]) ** 2).sum(1))]
        out.append((ox + (c + 0.5) * res, oy + (r + 0.5) * res, float(size)))
    return out


# --------------------------------------------------------------------------- #
# Generic behaviours
# --------------------------------------------------------------------------- #
class Condition(py_trees.behaviour.Behaviour):
    def __init__(self, name, keys, fn):
        super().__init__(name)
        self.fn = fn
        self.bb = self.attach_blackboard_client(name=name)
        for k in keys:
            self.bb.register_key(key=k, access=Access.READ)

    def update(self):
        return Status.SUCCESS if self.fn(self.bb) else Status.FAILURE


class Idle(py_trees.behaviour.Behaviour):
    def __init__(self, ctx):
        super().__init__('Stop')
        self.ctx = ctx

    def initialise(self):
        self.ctx.cmd_pub.publish(Twist())

    def update(self):
        return Status.RUNNING


class Spin(py_trees.behaviour.Behaviour):
    """Fallback when there is no map / no frontier: rotate in place (also scans for the victim)."""
    def __init__(self, ctx):
        super().__init__('SpinScan')
        self.ctx = ctx

    def update(self):
        t = Twist()
        t.angular.z = 0.6
        self.ctx.cmd_pub.publish(t)
        return Status.RUNNING

    def terminate(self, new_status):
        self.ctx.cmd_pub.publish(Twist())


class NavBase(py_trees.behaviour.Behaviour):
    """Thin Nav2 NavigateToPose client usable from a behaviour."""
    def __init__(self, name, ctx):
        super().__init__(name)
        self.ctx = ctx
        self.client = None
        self._reset()

    def _reset(self):
        self.send_future = self.result_future = self.handle = None

    def setup(self, **kwargs):
        self.client = ActionClient(kwargs['node'], NavigateToPose, 'navigate_to_pose')
        return True

    def send(self, gx, gy, yaw):
        if not self.client.server_is_ready():
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'                  # shared frame; stamp 0 -> latest TF
        goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self._reset()
        self.send_future = self.client.send_goal_async(goal)
        return True

    def poll(self):
        if self.handle is None:
            if not self.send_future.done():
                return Status.RUNNING
            self.handle = self.send_future.result()
            if not self.handle.accepted:
                return Status.FAILURE
            self.result_future = self.handle.get_result_async()
        if self.result_future.done():
            ok = self.result_future.result().status == GoalStatus.STATUS_SUCCEEDED
            return Status.SUCCESS if ok else Status.FAILURE
        return Status.RUNNING

    def cancel(self):
        if self.send_future is None:
            return
        if self.handle is not None:
            if self.result_future is None or not self.result_future.done():
                self.handle.cancel_goal_async()
        else:
            self.send_future.add_done_callback(
                lambda f: f.result().cancel_goal_async() if f.result().accepted else None)
        self._reset()

    def terminate(self, new_status):
        if new_status == Status.INVALID:       # preempted by a higher-priority branch
            self.cancel()


# --------------------------------------------------------------------------- #
# Behaviour 1: search (multi-robot frontier exploration on the merged map)
# --------------------------------------------------------------------------- #
class ExploreFrontier(NavBase):
    REEVAL_S = 6.0

    def __init__(self, ctx):
        super().__init__('ExploreFrontier', ctx)
        self.bb = self.attach_blackboard_client(name='ExploreFrontier')
        for k in ('merged_map', 'other_goal'):
            self.bb.register_key(key=k, access=Access.READ)
        self.target, self.t_sel, self.blacklist = None, 0.0, []

    def initialise(self):
        self.target = None
        self._reset()

    def terminate(self, new_status):
        super().terminate(new_status)
        if new_status == Status.INVALID and self.target is not None:   # Timeout fired / pre-empted
            self.blacklist.append((*self.target, self.ctx.now()))
        self.target = None
        if self.ctx is not None:
            self.ctx.publish_goal(None)

    def _ranked_frontiers(self, pose, now):
        ctx = self.ctx
        px, py_ = pose[0], pose[1]
        other = ctx.pose_of(ctx.other)
        og = self.bb.other_goal
        self.blacklist = [b for b in self.blacklist if now - b[2] < 60.0]
        ranked = []
        for x, y, size in compute_frontiers(self.bb.merged_map):
            if any(math.hypot(x - bx, y - by) < 1.0 for bx, by, _ in self.blacklist):
                continue
            d = math.hypot(x - px, y - py_)
            if d < 0.8:
                continue
            u = min(size, 60.0) / (d + 1.0)
            if other is not None and math.hypot(x - other[0], y - other[1]) < d:
                u *= 0.6                                  # closer to the other robot: leave it to them
            if og is not None and math.hypot(x - og[0], y - og[1]) < 3.0:
                u *= 0.2                                  # other robot is already heading there
            ranked.append((u, x, y))
        ranked.sort(reverse=True)
        return ranked

    def update(self):
        ctx, now = self.ctx, self.ctx.now()
        pose = ctx.pose_of(ctx.ns)
        if pose is None or self.bb.merged_map is None:
            return Status.FAILURE
        if self.target is not None:
            st = self.poll()
            if st == Status.SUCCESS:
                self.target = None
                ctx.publish_goal(None)
                return Status.SUCCESS
            if st == Status.FAILURE:
                self.blacklist.append((*self.target, now))
                self.target = None
                ctx.publish_goal(None)
                return Status.FAILURE
            if now - self.t_sel < self.REEVAL_S:
                return Status.RUNNING
        ranked = self._ranked_frontiers(pose, now)
        if self.target is not None:                        # periodic re-evaluation
            if any(math.hypot(x - self.target[0], y - self.target[1]) < 1.0 for _, x, y in ranked):
                self.t_sel = now
                return Status.RUNNING
            self.cancel()
            self.target = None
        if not ranked:
            return Status.FAILURE
        _, x, y = ranked[0]
        yaw = math.atan2(y - pose[1], x - pose[0])
        if not self.send(x, y, yaw):
            return Status.RUNNING
        self.target, self.t_sel = (x, y), now
        ctx.publish_goal(self.target)
        ctx.node.get_logger().info(f'[explore] frontier ({x:.2f}, {y:.2f})')
        return Status.RUNNING


# --------------------------------------------------------------------------- #
# Behaviour 2: respond / confirm
# --------------------------------------------------------------------------- #
class NavigateToVictim(NavBase):
    """Go to a standoff point near the (possibly refined) victim estimate; retry from other angles on failure."""
    ATTEMPT_S = 40.0            # give up on one standoff point after this long and try another angle

    def __init__(self, ctx):
        super().__init__('NavigateToVictim', ctx)
        self.bb = self.attach_blackboard_client(name='NavigateToVictim')
        self.bb.register_key(key='victim', access=Access.READ)
        self.base_angle, self.attempt, self.last_v, self.t_sent = None, 0, None, 0.0

    def initialise(self):
        self._reset()
        self.base_angle, self.attempt, self.last_v, self.t_sent = None, 0, None, 0.0

    def _goal(self, v):
        a = self.base_angle + ((self.attempt + 1) // 2) * 0.8 * (1 if self.attempt % 2 else -1)
        gx = v['x'] + self.ctx.standoff * math.cos(a)
        gy = v['y'] + self.ctx.standoff * math.sin(a)
        return gx, gy, math.atan2(v['y'] - gy, v['x'] - gx)

    def update(self):
        v, pose = self.bb.victim, self.ctx.pose_of(self.ctx.ns)
        if v is None or pose is None:
            return Status.RUNNING
        if self.base_angle is None:
            self.base_angle = math.atan2(pose[1] - v['y'], pose[0] - v['x'])
        moved = self.last_v is not None and math.hypot(v['x'] - self.last_v[0], v['y'] - self.last_v[1]) > 0.5
        need_send = self.send_future is None or moved
        if not need_send:
            st = self.poll()
            if st == Status.FAILURE or (st == Status.RUNNING
                                        and self.ctx.now() - self.t_sent > self.ATTEMPT_S):
                self.cancel()
                self.attempt += 1
                need_send = True
            else:
                return Status.RUNNING          # RUNNING, or arrived (WithinRange will take over)
        if moved:
            self.cancel()
        if self.send(*self._goal(v)):
            self.last_v = (v['x'], v['y'])
            self.t_sent = self.ctx.now()
            self.ctx.node.get_logger().info(
                f"[confirm] heading to victim at ({v['x']:.2f}, {v['y']:.2f}), attempt {self.attempt}")
        return Status.RUNNING


class WithinRange(py_trees.behaviour.Behaviour):
    def __init__(self, ctx):
        super().__init__('WithinRange?')
        self.ctx = ctx
        self.latched = False
        self.bb = self.attach_blackboard_client(name='WithinRange?')
        self.bb.register_key(key='victim', access=Access.READ)

    def update(self):
        if self.latched:
            return Status.SUCCESS
        v, pose = self.bb.victim, self.ctx.pose_of(self.ctx.ns)
        if v is None or pose is None:
            return Status.FAILURE
        if math.hypot(v['x'] - pose[0], v['y'] - pose[1]) <= self.ctx.confirm_range:
            self.latched = True
            return Status.SUCCESS
        return Status.FAILURE


class Hold(py_trees.behaviour.Behaviour):
    """Stay put and announce confirmation (re-published at 1 Hz, latched)."""
    def __init__(self, ctx):
        super().__init__('HoldAndBroadcast')
        self.ctx, self.last = ctx, -1e9

    def initialise(self):
        self.ctx.cmd_pub.publish(Twist())
        self.ctx.node.get_logger().info(f'[confirm] {self.ctx.ns} CONFIRMED victim')

    def update(self):
        now = self.ctx.now()
        if now - self.last > 1.0:
            self.ctx.confirm_pub.publish(String(data=self.ctx.ns))
            self.last = now
        return Status.RUNNING


# --------------------------------------------------------------------------- #
def _composite(cls, name, children):
    try:
        c = cls(name=name, memory=False)       # py_trees >= 2.2
    except TypeError:
        c = cls(name=name)                     # older py_trees
    c.add_children(children)
    return c


def build_tree(ctx):
    """Same tree for both robots (see module docstring). ctx=None is allowed for rendering only."""
    S, F = py_trees.composites.Sequence, py_trees.composites.Selector
    explore = py_trees.decorators.Timeout(name='Timeout(45s)', child=ExploreFrontier(ctx), duration=45.0)
    return _composite(F, 'Root', [
        _composite(S, 'MissionComplete', [
            Condition('BothConfirmed?', ['confirmed'], lambda bb: len(bb.confirmed) >= 2),
            Idle(ctx)]),
        _composite(S, 'ConfirmVictim', [
            Condition('VictimKnown?', ['victim'], lambda bb: bb.victim is not None),
            _composite(F, 'ApproachOrHold', [
                _composite(S, 'AtVictim', [WithinRange(ctx), Hold(ctx)]),
                NavigateToVictim(ctx)])]),
        _composite(F, 'Search', [explore, Spin(ctx)]),
    ])


def render(directory='docs'):
    """Write docs/bt_robot.{dot,png,svg}: the tree both waffles run."""
    import os
    os.makedirs(directory, exist_ok=True)
    root = build_tree(None)
    py_trees.display.render_dot_tree(root, name='bt_robot', target_directory=directory,
                                     with_blackboard_variables=False)
    print(py_trees.display.unicode_tree(root))
    print(f'written to {os.path.abspath(directory)}/bt_robot.png')


def render_main():
    import sys
    render(sys.argv[1] if len(sys.argv) > 1 else 'docs')


class RobotBT(Node):
    def __init__(self):
        super().__init__('bt_node')
        self.declare_parameter('other_ns', 'waffle2')
        self.declare_parameter('confirm_range', 1.2)   # < 2 m success radius, with margin for estimate error
        self.declare_parameter('standoff', 0.9)
        ns = self.get_namespace().strip('/')
        self.ctx = Ctx(self, ns, self.get_parameter('other_ns').value,
                       self.get_parameter('confirm_range').value,
                       self.get_parameter('standoff').value)

        self.bb = py_trees.blackboard.Client(name='ros_io')
        for k in ('merged_map', 'victim', 'confirmed', 'other_goal'):
            self.bb.register_key(key=k, access=Access.WRITE)
        self.bb.merged_map, self.bb.victim = None, None
        self.bb.confirmed, self.bb.other_goal = set(), None

        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(String, '/victim_report', self.on_report, LATCHED)
        self.create_subscription(String, '/victim_confirmed', self.on_confirmed, LATCHED)
        self.create_subscription(PointStamped, f'/{self.ctx.other}/exploration_goal', self.on_other_goal, 10)

        self.t0 = None
        self.done = False
        self.create_timer(1.0, self.clock)

    def on_map(self, m):
        self.bb.merged_map = m

    def on_other_goal(self, m):
        self.bb.other_goal = None if m.point.x > FAR / 2 else (m.point.x, m.point.y)

    def on_report(self, msg):
        try:
            r = json.loads(msg.data)
            new = {'x': float(r['x']), 'y': float(r['y']), 'dist': float(r['dist']), 'by': r['robot']}
        except Exception:
            return
        cur = self.bb.victim
        if cur is None or new['dist'] <= cur['dist'] + 0.1:     # keep the closest (best) observation
            if cur is None:
                self.get_logger().info(f"[victim] reported by {new['by']} at ({new['x']:.2f}, {new['y']:.2f})")
            self.bb.victim = new

    def on_confirmed(self, msg):
        s = set(self.bb.confirmed)
        s.add(msg.data)
        self.bb.confirmed = s

    def clock(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None and t > 0:
            self.t0 = t
        if self.t0 is None or self.done:
            return
        el = t - self.t0
        if len(self.bb.confirmed) >= 2:
            self.done = True
            self.get_logger().info(f'*** MISSION COMPLETE in {el:.1f} s (limit 300 s) ***')
        elif el > 300:
            self.done = True
            self.get_logger().error('*** TIMEOUT: 300 s elapsed without confirmation ***')


def main():
    rclpy.init()
    node = RobotBT()
    tree = py_trees_ros.trees.BehaviourTree(root=build_tree(node.ctx), unicode_tree_debug=False)
    tree.setup(node=node, timeout=15.0)
    tree.tick_tock(period_ms=200)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        tree.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()