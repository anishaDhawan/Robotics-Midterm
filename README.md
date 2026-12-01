# Team 2 — Final Project: Two-Robot Victim Search (ROS 2 Humble + py_trees_ros)

Two TurtleBot3 **Waffles** explore the Gazebo **House** world, find the human victim with
**YOLOv8 + the RGB-D camera**, and the robot that sees the victim **calls the other robot** to come and
confirm it. Mission succeeds when **both robots are within 2 m of the victim** (time limit: 5 minutes).

| Team member | Part |
|---|---|
| Olive Obianagha | Human detection (RGB-D) |
| Dhaval Pucha | Exploration |
| Anisha Dhawan | SLAM and goal state |
| Jianing Leng | Navigation, multi-robot BT |

- Algorithm and sources: [What_We_Used.md](What_We_Used.md)
- Behavior tree picture and explanation: [docs/BEHAVIOR_TREE.md](docs/BEHAVIOR_TREE.md)
- Notes for an AI assistant (Claude) working on this repo: [CLAUDE.md](CLAUDE.md)

---

## 1. One-time setup (Ubuntu 22.04 + ROS 2 Humble)

```bash
sudo apt update
```

```bash
sudo apt install -y ros-humble-turtlebot3* ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-gazebo-ros-pkgs ros-humble-py-trees ros-humble-py-trees-ros \
  python3-scipy python3-pip python3-rosdep graphviz
```

YOLO (ultralytics). Keep NumPy below 2, otherwise `cv_bridge` crashes with
`numpy.core.multiarray failed to import`:

```bash
pip3 install ultralytics "numpy<2"
```

## 2. Get this branch and build

If you do not have the repo yet:

```bash
cd ~ && git clone https://github.com/anishaDhawan/Robotics-Midterm.git
```

Switch to this branch:

```bash
cd ~/Robotics-Midterm && git fetch origin && git checkout jianing-update && git pull
```

Build (do this again after every `git pull`):

```bash
cd ~/Robotics-Midterm/ros2_ws && source /opt/ros/humble/setup.bash && rosdep install --from-paths src --ignore-src -r -y && colcon build --symlink-install
```

> No `sudo cp` of the world file is needed any more: the House + human world and the YOLO weights
> are installed with the `team2` package (`share/team2/worlds`, `share/team2/models`).

## 3. Run the final project (ONE terminal)

```bash
cd ~/Robotics-Midterm/ros2_ws && source install/setup.bash && export TURTLEBOT3_MODEL=waffle
```

```bash
ros2 launch team2 multi_robot_bt.launch.py rviz:=true victim_truth:='[3.5, 1.8]'
```

What happens (staggered start):

| t (s) | started |
|---|---|
| 0 | Gazebo (House + human), `waffle1` at (1.3, 3.2), `waffle2` at (-4.0, 1.8), map merger |
| 10 | slam_toolbox for each robot -> `/waffle1/map`, `/waffle2/map` -> merged `/map` |
| 14 | Nav2 for each robot (plans on the merged `/map`) |
| 24 | `bt_robot` + `victim_detector` for each robot, and `mission_monitor` (mission clock starts) |

Launch arguments:

| argument | default | meaning |
|---|---|---|
| `rviz` | `false` | open RViz with both robots + merged map |
| `victim_truth` | `[0.0]` (off) | real victim (x, y). With it, the monitor uses the **real** 2 m success check |
| `auto_shutdown` | `false` | stop everything when the mission finishes |
| `gui` | `true` | Gazebo window (set `false` on a slow laptop) |
| `world` | package world | another `.world` file to test with |

## 4. Watch / test (second terminal)

```bash
cd ~/Robotics-Midterm/ros2_ws && source install/setup.bash
```

Mission progress (state, who found it, when, confirmations, real distances):

```bash
ros2 topic echo /mission_status
```

Victim estimates from either robot:

```bash
ros2 topic echo /victim_report
```

Quick health checks if something does not move:

```bash
ros2 topic hz /waffle1/camera/depth/image_raw
```

```bash
ros2 run tf2_ros tf2_echo map waffle1/base_footprint
```

```bash
ros2 topic echo /map --once --field info
```

Expected log lines: `[explore] frontier (...)` -> `victim at (...)` (detector) ->
`[victim] reported by waffleN` -> `[confirm] heading to victim` -> `CONFIRMED victim` (both) ->
`*** MISSION COMPLETE in XX s ***`.

### Test checklist

1. **Default run**: `victim_truth:='[3.5, 1.8]'`; expect `MISSION COMPLETE` well under 300 s.
2. **Victim somewhere else / lying down**: edit the actor `<pose>` in
   `ros2_ws/src/team2/worlds/turtlebot3_house_with_human.world` (both `<pose>` lines under
   `<actor name="human">`; for lying, use roll `1.57`), rebuild, and pass the new `victim_truth`.
3. **Slow PC**: add `gui:=false` and/or lower the detector rate: `ros2 param set /waffle1/victim_detector rate_hz 2.0`.
4. **Unit tests** (no ROS needed):

```bash
cd ~/Robotics-Midterm/ros2_ws/src/team2 && python3 -m pytest test/test_victim_vision.py -q
```

5. **Re-draw the BT picture** (writes `docs/bt_robot.png`):

```bash
ros2 run team2 render_bt ~/Robotics-Midterm/docs
```

### Troubleshooting

| symptom | fix |
|---|---|
| `numpy.core.multiarray failed to import` | `pip3 install "numpy<2"` |
| Gazebo hangs / "address in use" from a previous run | `pkill -9 gzserver; pkill -9 gzclient` and relaunch |
| robots never move | wait ~30 s (Nav2 starts at 14 s, BT at 24 s); check `/map` and the TF command above |
| `no depth image -> using box-height range` warning | depth camera topic missing; detection still works but is less accurate |
| YOLO very slow | `gui:=false`, lower `rate_hz`, close other programs |

---

## Midterm (single robot) — kept for reference

The midterm version (one robot, `/goal1` `/goal2` `/goal3`, `/status`) is on the `main` branch;
see the README there. The RGB-D human-localisation work it builds on is on the
`olive-rgbd-human-location` branch.
