# ColorObject_SearchRobot

Autonomous mobile robot built with **ROS 2 Humble**, **Gazebo Classic 11**, **OpenCV**, **SLAM Toolbox**, **AMCL**, **TF2**, and **Nav2**.  
A TurtleBot3 Burger (`burger_cam`) rotates and searches the arena using its wide-angle camera (with Nav2 occlusion patrolling) while the user places a red ball anywhere in Gazebo using the mouse (or optionally spawns one randomly), detects the ball via HSV color segmentation, estimates its 3D/map coordinates using camera geometry, LiDAR fusion, and TF2 transforms, and navigates autonomously to the ball while avoiding obstacles.

---

## Features & Objectives
- **Gazebo Simulation:** TurtleBot3 Burger with camera and 360° LiDAR (`turtlebot3_burger_cam`) inside `color_search_world.world`.
- **Interactive Mouse Ball Placement:** Custom Gazebo GUI plugin (`libmouse_ball_spawner_plugin.so`) lets the user left-click anywhere on the arena floor in Gazebo (or `Ctrl+Click` when toggled off) to place or relocate a red ball, plus a `Red Ball` model in Gazebo's **Insert** panel.
- **Random Ball Spawning (Optional):** Custom Python node (`ball_spawner`, or `auto_spawn_ball:=true`) samples a valid free-space location from the occupancy map (enforcing obstacle clearance and minimum distance from the robot) and spawns `red_ball` via `/spawn_entity`.
- **Mapping & Localization:** Pre-mapped environment via SLAM Toolbox (`slam.launch.py`, `slam_params.yaml`) and automatic AMCL localization (`set_initial_pose: true`).
- **Autonomous Search & Occlusion Recovery:** Continuous rotation search with Nav2 fallback patrolling to clear viewpoints if a pillar occludes the ball.
- **Computer Vision & 3D Localization:** OpenCV HSV segmentation, wide-angle camera lens ray projection (`camera_link`), apparent angular-size distance estimation, non-static-map LiDAR cross-checking, and TF2 transformation to the `map` frame.
- **Autonomous Navigation:** Computes an obstacle-free standoff goal facing the ball and navigates via Nav2 `NavigateToPose` with close-range visual confirmation.

---

## Package Structure
```text
color_object_search/
├── color_object_search/
│   ├── __init__.py
│   ├── ball_spawner.py          # Random valid-pose Gazebo red ball spawner
│   ├── color_search_node.py     # Search, HSV detection, TF2 estimation & Nav2 state machine
│   └── map_utils.py             # PGM/YAML occupancy map loader & clearance queries
├── config/
│   ├── nav2_params.yaml         # AMCL, Nav2 planner/controller, costmaps & velocity smoother
│   └── slam_params.yaml         # SLAM Toolbox configuration
├── include/color_object_search/
│   └── mouse_ball_spawner_plugin.hpp
├── launch/
│   ├── autonomous_search.launch.py  # Single-command full system bringup
│   ├── navigation.launch.py         # Nav2 + AMCL bringup
│   ├── simulation.launch.py         # Gazebo + TurtleBot3 burger_cam bringup
│   └── slam.launch.py               # Optional SLAM Toolbox mapping launch
├── maps/
│   ├── current_simulation_map.pgm
│   └── current_simulation_map.yaml
├── models/red_ball/
│   ├── model.config
│   └── model.sdf
├── rviz/
│   └── color_object_search.rviz
├── scripts/
│   ├── ball_spawner
│   └── color_search_node
├── src/
│   └── mouse_ball_spawner_plugin.cpp
├── test/
│   ├── test_flake8.py
│   ├── test_geometry_and_map.py
│   └── test_pep257.py
├── worlds/
│   └── color_search_world.world
├── CMakeLists.txt
└── package.xml
```

---

## Prerequisites
- **ROS 2 Humble** (`ros-humble-desktop`, `nav2_bringup`, `slam_toolbox`, `turtlebot3_gazebo`, `gazebo_ros_pkgs`, `cv_bridge`, `tf2_ros`, `tf2_geometry_msgs`)
- **Python packages:** `opencv-python` / `python3-opencv`, `numpy`, `pyyaml`
- Workspace dependency: `turtlebot3_simulations` (`turtlebot3_gazebo`) in the workspace or installed on `AMENT_PREFIX_PATH`

---

## Build & Test
```bash
source /opt/ros/humble/setup.bash
cd ~/ihsl/turtlebot3_ws
colcon build --packages-select color_object_search --symlink-install
source install/setup.bash
colcon test --packages-select color_object_search
colcon test-result --verbose
```

---

## Running the Project

### Option 1: Single-Command Full Launch (Recommended — Mouse Placement)
```bash
source /opt/ros/humble/setup.bash
source ~/ihsl/turtlebot3_ws/install/setup.bash
ros2 launch color_object_search autonomous_search.launch.py
```
Once Gazebo opens:
- **Left-click anywhere on the arena floor** (with `Place Red Ball: ON` in the top-left overlay, or hold `Ctrl+Click` anytime) to add the red ball with the mouse.
- Alternatively, insert **Red Ball** from Gazebo's left **Insert** tab with the mouse.
- The robot will automatically rotate to search, find the ball, and navigate to it. Click a new spot anytime to move the ball and trigger a new search.

Optional arguments:
- `auto_spawn_ball:=true` — automatically spawn a red ball at a random free pose instead of waiting for mouse input
- `use_rviz:=false` — disable RViz2
- `gui:=false` — run Gazebo headless
- `spawn_seed:=42` — deterministic ball spawn position (`-1` for random, used with `auto_spawn_ball:=true`)

### Option 2: Separate Terminals
Source ROS 2 and the workspace in each terminal:
```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
```

1. **Terminal 1 — Gazebo Simulation**
   ```bash
   ros2 launch color_object_search simulation.launch.py
   ```
2. **Terminal 2 — Nav2 & AMCL Localization**
   ```bash
   ros2 launch color_object_search navigation.launch.py
   ```
3. **Terminal 3 — RViz2 (Optional)**
   ```bash
   ros2 run rviz2 rviz2 -d $(ros2 pkg prefix color_object_search)/share/color_object_search/rviz/color_object_search.rviz --ros-args -p use_sim_time:=true
   ```
4. **Terminal 4 — Random Ball Spawner (Optional if `auto_spawn_ball:=true` below)**
   ```bash
   ros2 run color_object_search ball_spawner --ros-args -p use_sim_time:=true
   ```
5. **Terminal 5 — Autonomous Search & Navigation**
   ```bash
   # Use auto_spawn_ball:=false if you already ran Terminal 4 manually
   ros2 run color_object_search color_search_node --ros-args -p use_sim_time:=true -p auto_spawn_ball:=true
   ```

### Optional: Re-Mapping with SLAM Toolbox
Run alongside Terminal 1 instead of `navigation.launch.py`:
```bash
ros2 launch color_object_search slam.launch.py
ros2 run turtlebot3_teleop teleop_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/turtlebot3_ws/src/color_object_search/maps/current_simulation_map
```

---

## How Detection & Navigation Work
1. **Detection:** Subscribes to `/camera/image_raw`, converts BGR to HSV, thresholds red across both hue wrap-around bands (`[0, 10]` and `[165, 180]`), applies morphological closing, and tracks the largest valid contour.
2. **Position Estimation:** Centers the ball in the frame, projects the centroid and apparent angular width through the `turtlebot3_burger_cam` wide-angle lens model (`camera_link`), refines range with non-static-map `/scan` returns along that bearing, and transforms the 3D point into the `map` frame via `TF2`.
3. **Navigation:** Computes an obstacle-free standoff pose `0.38 m` in front of the estimated ball facing it, publishes `/detected_ball_marker`, and sends a `NavigateToPose` goal to Nav2. Upon arrival, it performs a visual confirmation/refinement check before stopping.
