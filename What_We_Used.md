# What We Used

## Final project (two robots), `team2` package on this branch

### Simulation
- Gazebo Classic 11 + `turtlebot3_gazebo`, House world with one human **actor** at (3.5, 1.8)
  (`ros2_ws/src/team2/worlds/turtlebot3_house_with_human.world`).
- Two TurtleBot3 Waffles in namespaces `waffle1` and `waffle2` (`launch/two_waffles.launch.py`, based on the ROBOTIS
  multi-robot launch). Each robot's SDF is patched at launch so its frames are prefixed
  (`waffleN/odom`, `waffleN/base_footprint`, `waffleN/base_scan`) and its camera becomes an **RGB-D camera**
  (640×480, 10 Hz).
- Note: the LIDAR cannot see Gazebo actors, so the victim can only be found by **vision**.

### Mapping, map merging and the shared TF frame
- **slam_toolbox** (online sync), one instance per robot → `/waffle1/map`, `/waffle2/map`.
- **Map merging** (`map_merger.py`): The TurtleBot3 Gazebo odometry is reported in world coordinates, so each robot's
  SLAM map is already aligned with the world. The merger overlays both grids (occupied wins, unknown never
  overwrites known) into one `/map` in the `map` frame. Static TFs `map → waffleN/map` (identity) put both robots in
  the **same map frame**.

### Navigation and exploration
- **Nav2** per robot (`launch/navigation_launch.py` patches the params per namespace). The global costmap uses
  the **merged** `/map`, so a robot can plan through rooms the *other* robot explored. The local costmap uses the
  robot's own LIDAR, which also handles dynamic obstacles (including the other robot).
- **Frontier exploration** inside the BT (`ExploreFrontier`): frontier cells are found with NumPy/SciPy
  (free cells next to unknown, away from walls) and clustered. Each cluster is scored by size / distance. Clusters
  closer to the other robot, or near the other robot's published goal, are down-weighted, so the two robots spread
  out.

### Victim detection (Vision + OpenCV)
- **YOLOv8n** (ultralytics) person detection on the colour image (`victim_detector.py`).
- If no person is found upright, the image is **rotated ±90° with OpenCV** and YOLO runs again. This catches people
  lying on the floor. The idea comes from Olive's RGB-D work on `olive-rgbd-human-location`.
- **Range from the depth image**: the median of the nearest depth cluster inside the person's box. If no depth is
  available, it falls back to the box-height estimate.
- Pixel bearing + range + the robot pose from TF (`map → waffleN/base_footprint`, at the image time) give the
  victim's (x, y) on the map.
- A location is published only after **3 consecutive estimates agree within 0.6 m** (`Confirmation`, also
  adapted from the rgbd branch). This rejects one-frame false positives.

### Planning / coordination: Behavior Trees
- **py_trees + py_trees_ros** (`bt_robot.py`). Both robots run the same reactive tree:
  `MissionComplete` > `ConfirmVictim` > `Search`. See [docs/BEHAVIOR_TREE.md](docs/BEHAVIOR_TREE.md).
- Robot-to-robot communication is topic-only: `/victim_report` (the finder calls the other robot),
  `/victim_confirmed` and `/waffleN/exploration_goal`.
- `mission_monitor.py` publishes `/mission_status` and checks the real success criterion
  (both robots ≤ 2 m from the true victim position) and the 300 s timeout.

## Midterm (single robot), `main` branch
- SLAM: slam_toolbox. Path planning: Nav2 (global costmap for paths, local costmap for avoiding obstacles).
- Exploration: frontier exploration, with LIDAR used for obstacle avoidance.
- Human detection: YOLOv8 plus TF2 transforms to the global frame. The RGB-D version (pose + segmentation + depth)
  is on `olive-rgbd-human-location`.

## Sources
- ROBOTIS TurtleBot3 simulations (multi-robot launch, waffle model), Apache-2.0:
  https://github.com/ROBOTIS-GIT/turtlebot3_simulations
- Nav2: https://docs.nav2.org, slam_toolbox: https://github.com/SteveMacenski/slam_toolbox
- py_trees / py_trees_ros: https://py-trees.readthedocs.io, https://github.com/splintered-reality/py_trees_ros
- Frontier exploration idea: Yamauchi (1997); m-explore / explore_lite: https://github.com/hrnr/m-explore
- Ultralytics YOLOv8: https://docs.ultralytics.com/models/yolov8/
- gazebo_ros depth camera plugin: https://github.com/ros-simulation/gazebo_ros_pkgs
- BT-Playground (Assignment 4): https://herolab-uga.github.io/robotics-bt-playground/
- AI assistance (Claude) was used to help write and refactor code; the team reviewed and tested it.
