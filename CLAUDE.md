# CLAUDE.md — context for an AI assistant working on this repo

## What this is
A university robotics final project (ROS 2 **Humble**, Gazebo **Classic 11**, Ubuntu 22.04). Two TurtleBot3
Waffles (`waffle1`, `waffle2`) explore the House world, find one human (a Gazebo *actor*; LIDAR cannot see it)
with YOLOv8 + an RGB-D camera, and the finder "calls" the other robot. Success means both robots are within 2 m of
the victim, within 5 minutes. Behaviour comes from **py_trees_ros**. The students must be able to explain every
line, so keep code simple and commented, and avoid clever abstractions.

Working branch for the final project: `jianing-update` (built on `jianing-final`). `main` holds the midterm.

## Run / test
- Build: `cd ros2_ws && colcon build --symlink-install && source install/setup.bash`
- Run everything: `ros2 launch team2 multi_robot_bt.launch.py rviz:=true victim_truth:='[3.5, 1.8]'`
- Status: `ros2 topic echo /mission_status`
- ROS-free unit tests: `cd ros2_ws/src/team2 && python3 -m pytest test/test_victim_vision.py -q`
- BT picture: `ros2 run team2 render_bt <dir>` (needs graphviz)

## Architecture (package `ros2_ws/src/team2`)
| file | role |
|---|---|
| `launch/multi_robot_bt.launch.py` | entry point; staggered start: sim 0 s → SLAM 10 s → Nav2 14 s → BT + detector + monitor 24 s |
| `launch/two_waffles.launch.py` | Gazebo + 2 robots; patches the SDF: prefixed frames, **base_footprint** (not base_link: RSP already publishes base_footprint→base_link), camera → depth camera 640×480 @10 Hz |
| `launch/navigation_launch.py` | per-robot Nav2; `_patch_params` sets frames/topics; global costmap on merged `/map` in frame `map` |
| `config/w{1,2}_slam.yaml`, `config/nav2_params_w{1,2}.yaml` | per-robot SLAM / Nav2 params |
| `team2/map_merger.py` | `/waffle1/map` + `/waffle2/map` → `/map` (24 m square centred on origin) |
| `team2/bt_robot.py` | the BT (tree in module docstring + `build_tree`), frontier detection, Nav2 action client |
| `team2/victim_detector.py` | YOLO (+ ±90° rotated views) + depth → `/victim_report` (JSON String, latched) |
| `team2/victim_vision.py` | pure-numpy maths for the detector (unit-tested) |
| `team2/mission_monitor.py` | `/mission_status`, real 2 m check if `victim_truth` given, 300 s timeout |
| `worlds/turtlebot3_house_with_human.world` | House + human actor at (3.5, 1.8) |
| `models/yolov8n.pt` | YOLO weights (installed to share/team2/models) |
| midterm leftovers: `navigation.py`, `explore_node.py`, `human_location*.py`, `vision_detector.py`, `goal*.py`, `midterm.launch.py`, `house.launch.py` | not used by the final launch |

## Frames and topics
- TF: `map` →(static identity) `waffleN/map` →(slam_toolbox) `waffleN/odom` →(Gazebo diff-drive) `waffleN/base_footprint` →(RSP) `waffleN/base_link` …
- Gazebo diff-drive odometry is in **world** coordinates (odometry_source defaults to world), so all maps line up with
  the world and the spawn offsets in `map_merger` are 0.
- Inter-robot topics: `/victim_report`, `/victim_confirmed` (latched String), `/waffleN/exploration_goal` (PointStamped).
- Per robot: `/waffleN/scan`, `/waffleN/odom`, `/waffleN/cmd_vel`, `/waffleN/camera/{image_raw,depth/image_raw,camera_info}`, `/waffleN/navigate_to_pose`.

## Verification status (be honest about this)
- Checked off-robot: the BT logic in a stubbed tick simulation (search → frontier timeout → victim call → retry → confirm
  → stop), the vision maths (pytest), the SDF patch against the upstream humble `model.sdf`, and Python compilation.
- **Not yet run in Gazebo** after the `jianing-update` changes: the depth-camera patch, the base_footprint TF fix
  and the YOLO rotation path need a real run. If something breaks, check `ros2 topic list | grep camera` and
  `tf2_echo map waffle1/base_footprint` first.

## Conventions
- Python, ament_python, flake8-ish style, line length ≈ 110.
- py_trees 2.2 API: composites need `memory=`; use `_composite()` helper in `bt_robot.py`.
- Don't put secrets or absolute home paths in launch files; use `get_package_share_directory`.
