# Behavior Tree (both robots)

![Behavior tree](bt_robot.png)

`waffle1` and `waffle2` run **the same tree** (`ros2_ws/src/team2/team2/bt_robot.py`), so
`bt_waffle1.png` and `bt_waffle2.png` are identical. They only differ by namespace and by `other_ns`
(the robot each one calls or avoids). The tree is ticked at **5 Hz** by `py_trees_ros`.

## How to read it

- **Selector** (cyan octagon, `?`): tries children left to right and returns the first one that does not fail.
  The root is *reactive* (`memory=False`), so every tick it re-checks the higher-priority branches.
  If the victim appears while a robot is exploring, `ConfirmVictim` **pre-empts** `Search`, and the
  Nav2 frontier goal is cancelled in `terminate()`.
- **Sequence** (orange box, `→`): runs children in order and fails as soon as one fails (used as *guard → action*).
- Grey ellipses are leaves (conditions end in `?`). The white ellipse is a decorator.

| Branch | Runs when | What it does |
|---|---|---|
| `MissionComplete` | `/victim_confirmed` contains **both** robot names | `Stop`: publish zero velocity |
| `ConfirmVictim` | any robot published `/victim_report` | if `WithinRange?` (≤ 1.2 m of the estimate, latched) → `HoldAndBroadcast` publishes `/victim_confirmed` once per second; otherwise `NavigateToVictim` sends a Nav2 goal 0.9 m from the victim, facing it. It retries from a different angle if Nav2 fails or one attempt takes more than 40 s |
| `Search` | nothing better to do | `Timeout(45s)` → `ExploreFrontier`: chooses the best frontier on the **merged** map, scored by size / distance. It down-weights frontiers that are closer to the other robot or near the other robot's current goal (`/<other>/exploration_goal`). A frontier that times out or fails is blacklisted for 60 s. If there is no map or frontier yet, `SpinScan` rotates in place so the camera keeps looking |

### "Calling the other robot"

The detector of whichever robot sees the victim publishes `/victim_report`, a latched JSON message with x, y,
range and the robot's name. Both BTs subscribe to it, so on the **next tick** both robots switch from `Search` to
`ConfirmVictim`. The finder only has to close in, while the other robot drives across the house. The robots never
share a blackboard: each BT has its own, filled from ROS topics, just like the robots in the BT-Playground assignment.

## Mapping to the BT-assignment node types

| Assignment concept | Where it is here |
|---|---|
| Selector with priorities | `Root`, `ApproachOrHold`, `Search` |
| Sequence (guard → action) | `MissionComplete`, `ConfirmVictim`, `AtVictim` |
| Condition | `BothConfirmed?`, `VictimKnown?`, `WithinRange?` |
| **Timeout** | `Timeout(45s)` around `ExploreFrontier`, plus the 40 s per-attempt deadline inside `NavigateToVictim` |
| **Cooldown** / rate-limited publish | `HoldAndBroadcast` publishes at most once per second |
| Publish / Read Topic (no shared blackboard) | `/victim_report`, `/victim_confirmed`, `/<ns>/exploration_goal` |
| Repeat / persistent loop | the reactive root is ticked forever by `tick_tock(200 ms)` |
