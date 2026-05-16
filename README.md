# AGV ROS 2 Workspace

A ROS 2 (Humble / Iron) simulation and autonomy stack for a differential-drive Autonomous Ground Vehicle (AGV). The robot is modelled after a UGV Rover PT platform capable of carrying up to 600 kg. Implemented: Gazebo Sim integration, 2D LiDAR SLAM, Nav2 autonomous navigation, and three simulation environments (empty, obstacle course, warehouse).

---

## Robot Specifications

| Property | Value |
|---|---|
| Drive type | Two-wheel differential drive |
| Chassis footprint | 927 mm × 758 mm |
| Total height | ~300 mm |
| Mass (with battery) | ~170 kg |
| Payload capacity | 600 kg |
| Wheel radius | 80 mm (R80 drive wheels) |
| Wheelbase | 610 mm |
| Ground clearance | 39.5 mm |

### Sensors

| Sensor | Rate | Range | Topic |
|---|---|---|---|
| 2D LiDAR | 15 Hz | 0.1–30 m, 720 rays, ±180° | `/scan` |
| IMU | 200 Hz | — | `/imu` |

### Actuators

| Joint | Max effort | Max velocity |
|---|---|---|
| `left_wheel_joint` | 200 N | 3 m/s |
| `right_wheel_joint` | 200 N | 3 m/s |

---

## Prerequisites

| Dependency | Version |
|---|---|
| ROS 2 | Humble or Iron |
| Gazebo Sim | Harmonic (gz-harmonic) |
| `ros_gz` bridge | Matching distro |
| `slam_toolbox` | Any compatible release |
| `nav2_bringup` + Nav2 stack | Matching distro |
| `robot_state_publisher` | Any |
| `rviz2` | Any |

```bash
sudo apt install ros-$ROS_DISTRO-ros-gz \
                 ros-$ROS_DISTRO-slam-toolbox \
                 ros-$ROS_DISTRO-navigation2 \
                 ros-$ROS_DISTRO-nav2-bringup \
                 ros-$ROS_DISTRO-robot-state-publisher \
                 ros-$ROS_DISTRO-rviz2 \
                 ros-$ROS_DISTRO-xacro
```

---

## Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Quick Start

### 1 — Visualise the robot model

```bash
ros2 launch robot_description display.launch.py
```

### 2 — Simulate in an empty world

```bash
ros2 launch robot_simulation gazebo.launch.py
```

### 3 — Simulate in the obstacle course (10 m × 10 m arena)

```bash
ros2 launch robot_simulation obstacle_sim.launch.py
```

### 4 — Simulate in the warehouse (20 m × 15 m facility)

```bash
ros2 launch robot_simulation warehouse_sim.launch.py
```

### 5 — Enable SLAM mapping (run alongside a simulation)

```bash
ros2 launch robot_slam slam.launch.py use_sim_time:=true
```

### 6 — Full autonomous navigation (warehouse + SLAM + Nav2 in one command)

```bash
ros2 launch robot_navigation nav_bringup.launch.py
```

RViz opens with the Nav2 default view. Use the **Nav2 Goal** button to send a goal, or via CLI:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{ pose: { header: { frame_id: map }, pose: { position: { x: 2.0, y: 0.0 } } } }"
```

### 7 — Run Nav2 alongside an existing sim + SLAM session

```bash
# Terminal 1 — simulation
ros2 launch robot_simulation warehouse_sim.launch.py

# Terminal 2 — SLAM
ros2 launch robot_slam slam.launch.py use_sim_time:=true

# Terminal 3 — Nav2
ros2 launch robot_navigation navigation.launch.py
```

### 8 — Drive the robot manually

```bash
# constant forward velocity
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}, angular: {z: 0.0}}" --rate 10

# or use keyboard teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 9 — Save the SLAM map to disk

```bash
ros2 run nav2_map_server map_saver_cli -f ~/warehouse_map
```

---

## Package Structure

```
src/
├── robot_description/    # URDF/xacro model + display launch
├── robot_interfaces/     # Custom msgs, srvs, actions  [planned]
├── robot_navigation/     # Nav2 stack configuration
├── robot_services/       # Auxiliary service nodes      [planned]
├── robot_simulation/     # Gazebo Sim worlds + bridges
├── robot_slam/           # slam_toolbox configuration
├── robot_tasks/          # Mission / task management    [planned]
└── robot_vision/         # Camera-based perception      [planned]
```

### robot_description

- `urdf/robot.urdf.xacro` — full robot model with chassis, platform, wheels, LiDAR, IMU
- `launch/display.launch.py` — spawn in RViz without simulation

### robot_simulation

| File | Purpose |
|---|---|
| `launch/gazebo.launch.py` | Master launcher: Gazebo + bridges + RViz + robot spawn |
| `launch/obstacle_sim.launch.py` | Thin wrapper — defaults to `obstacles.sdf` |
| `launch/warehouse_sim.launch.py` | Thin wrapper — defaults to `warehouse.sdf`, spawns at south aisle |
| `scripts/scan_relay` | Republishes `/scan_raw` → `/scan` with a guaranteed `frame_id` |
| `worlds/empty.sdf` | 100 m ground plane only |
| `worlds/obstacles.sdf` | 10 m × 10 m arena with walls, pillars, boxes |
| `worlds/warehouse.sdf` | 20 m × 15 m warehouse with shelving racks and loading dock |

#### Warehouse layout

```
Y ↑  +7.5 ┌───────────────────────────────────────────────────────┐
           │         Loading dock  (pallets, box stacks)           │
     +1.75 │ ██████████████ rack_north ██ X cross-aisle ██████████ │
     +1.25 ├────────────────────────  N-S aisle  ─────────────────┤
     -1.25 │ ██████████████ rack_mid  ██          ██████████████  │
     -1.75 ├────────────────────────  N-S aisle  ─────────────────┤
     -4.25 │ ██████████████ rack_south██          ██████████████  │
     -4.75 ├────────────────────────  South end aisle  ───────────┤
     -7.5  └───────────────────────────────────────────────────────┘
           X: -10                     0 (cross-aisle)           +10
```

Robot default spawn: `(0, -6.5, 0.15)` — south end aisle, facing north.

### robot_slam

- `config/slam.yaml` — slam_toolbox parameters (Ceres solver, 5 cm resolution, loop closure enabled)
- `launch/slam.launch.py` — lifecycle launch with autostart

### robot_navigation

| File | Purpose |
|---|---|
| `config/nav2_params.yaml` | All Nav2 node parameters (controller, planner, costmaps, behaviors) |
| `launch/navigation.launch.py` | Nav2 stack only — expects sim + SLAM already running |
| `launch/nav_bringup.launch.py` | Full one-shot: warehouse sim + SLAM + Nav2 + RViz |

Key configuration choices:
- **Controller:** DWB local planner (well-tested for differential drive)
- **Planner:** NavFn/Dijkstra global planner
- **Robot footprint:** `[[-0.464, -0.379], …]` (exact chassis dimensions)
- **Speed limits:** 0.5 m/s linear, 0.8 rad/s angular
- **Inflation radius:** 0.55 m (robot half-width + safety margin)
- **`cmd_vel` flow:** controller/behaviors → `cmd_vel_nav` → velocity_smoother → `cmd_vel` → Gazebo

---

## Key Topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | → Robot | Drive command (output of velocity_smoother) |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | Nav2 internal | Raw command from controller/behaviors |
| `/scan` | `sensor_msgs/LaserScan` | ← Robot | LiDAR scan (frame-fixed) |
| `/odom` | `nav_msgs/Odometry` | ← Robot | Wheel odometry |
| `/imu` | `sensor_msgs/Imu` | ← Robot | IMU data |
| `/map` | `nav_msgs/OccupancyGrid` | ← SLAM | Occupancy grid |
| `/tf` | `tf2_msgs/TFMessage` | ↔ System | Full transform tree |
| `/joint_states` | `sensor_msgs/JointState` | ← Sim | Wheel joint states |
| `/clock` | `rosgraph_msgs/Clock` | ← Sim | Simulation time |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | ← User | Nav2 goal action |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | ← Nav2 | 3 m rolling local costmap |
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | ← Nav2 | Full-map global costmap |
| `/plan` | `nav_msgs/Path` | ← Nav2 | Current global path |

---

## Transform Tree

```
map
 └─ odom              (published by slam_toolbox)
     └─ base_footprint (published by robot_state_publisher)
         └─ base_link
             ├─ chassis_link
             │   └─ platform_link
             ├─ left_wheel_link
             ├─ right_wheel_link
             ├─ caster_fl_link  caster_fr_link
             ├─ caster_rl_link  caster_rr_link
             ├─ laser_link
             └─ imu_link
```

---

## Launch Arguments

### gazebo.launch.py

| Argument | Default | Description |
|---|---|---|
| `world` | `empty.sdf` | Absolute path to SDF world file |
| `x` | `0.0` | Spawn X (m) |
| `y` | `0.0` | Spawn Y (m) |
| `z` | `0.15` | Spawn Z (m) |
| `yaw` | `0.0` | Spawn yaw (rad) |
| `rviz` | `true` | Open RViz alongside Gazebo |

### navigation.launch.py

| Argument | Default | Description |
|---|---|---|
| `params_file` | `config/nav2_params.yaml` | Nav2 parameters file |
| `use_sim_time` | `true` | Use simulation clock |
| `autostart` | `true` | Auto-configure and activate lifecycle nodes |

### nav_bringup.launch.py

Accepts all `gazebo.launch.py` arguments plus `params_file`, `slam_params_file`, and `rviz`.

---

## Roadmap

| Package | Status | Next steps |
|---|---|---|
| `robot_description` | Done | — |
| `robot_simulation` | Done | Add camera bridge |
| `robot_slam` | Done | Tune for warehouse environment |
| `robot_navigation` | Done | Tune DWB critics; consider Smac Lattice planner |
| `robot_interfaces` | Planned | Custom action for mission goals |
| `robot_tasks` | Planned | Behaviour tree / state machine |
| `robot_services` | Planned | Pick-and-place or docking service |
| `robot_vision` | Planned | Depth camera integration |
