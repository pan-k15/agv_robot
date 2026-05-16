# AGENTS.md — AGV ROS 2 Workspace

Context and conventions for AI coding agents working in this repository.

---

## Build & Verify

```bash
# From the workspace root
colcon build --symlink-install
source install/setup.bash

# Check a package builds in isolation
colcon build --packages-select robot_simulation --symlink-install

# Lint Python files
ament_flake8 src/robot_simulation/scripts/
ament_pep257 src/robot_simulation/scripts/

# No automated test suite yet — verify by launching and inspecting topics
ros2 launch robot_simulation warehouse_sim.launch.py
ros2 topic list
ros2 topic hz /scan
```

There are currently no unit or integration tests. New nodes should be verified by launching the simulation and checking that expected topics appear and publish at the correct rate.

---

## Repository Layout

```
ros2_ws/
├── src/
│   ├── robot_description/    # URDF/xacro model
│   ├── robot_interfaces/     # Custom msgs/srvs/actions  [empty placeholder]
│   ├── robot_navigation/     # Nav2 config (implemented)
│   ├── robot_services/       # Auxiliary services        [empty placeholder]
│   ├── robot_simulation/     # Gazebo worlds + bridges + relay
│   ├── robot_slam/           # slam_toolbox config
│   ├── robot_tasks/          # Mission management        [empty placeholder]
│   └── robot_vision/         # Perception                [empty placeholder]
├── README.md
└── AGENTS.md
```

**Implemented packages:** `robot_description`, `robot_simulation`, `robot_slam`, `robot_navigation`

**Placeholder packages** (`robot_interfaces`, `robot_services`, `robot_tasks`, `robot_vision`) contain only `CMakeLists.txt`, `package.xml`, and `LICENSE`. Do not add logic to them without being explicitly asked.

---

## Architecture

The system is split into four layers:

1. **Simulation layer** (`robot_simulation`): Gazebo Sim runs the physics. `ros_gz_bridge` (parameter_bridge) maps Gazebo topics to ROS 2 topics. `scan_relay` corrects the LiDAR frame ID before the scan reaches SLAM.

2. **Perception layer** (`robot_slam`): `slam_toolbox` (async lifecycle node) consumes `/scan` and `/tf` (odom→base_footprint) and produces `/map` plus the map→odom transform.

3. **Navigation layer** (`robot_navigation`): Nav2 stack reads `/scan`, `/map`, and `/tf`, and publishes velocity commands to drive the robot to goals. Seven Nav2 nodes managed by a single `lifecycle_manager_navigation`.

4. **Description layer** (`robot_description`): `robot_state_publisher` turns the URDF + `/joint_states` into the full TF tree. The URDF is pure xacro; do not hand-edit the generated URDF.

```
Gazebo Sim
  └─ ros_gz_bridge ─→ /odom  /joint_states  /scan_raw  /imu  /clock
  └─ scan_relay    ─→ /scan  (frame_id guaranteed = lidar_link)
  └─ robot_state_publisher ─→ /tf
SLAM toolbox  ←── /scan, /tf ──→ /map, /tf (map→odom)
Nav2 stack    ←── /scan, /map, /tf
  bt_navigator → controller_server / behavior_server
                       ↓ cmd_vel_nav
               velocity_smoother
                       ↓ /cmd_vel → ros_gz_bridge → Gazebo
```

---

## Coding Conventions

### Python nodes
- ROS 2 rclpy style: inherit from `rclpy.node.Node`, use `self.create_*` helpers.
- One node class per file.
- No bare `print()`; use `self.get_logger().info/warn/error`.
- Scripts that are ROS executables go in `<pkg>/scripts/` and must be listed as `install(PROGRAMS ...)` in `CMakeLists.txt`. Set executable bit.
- Type-hint public methods; skip annotations for trivial one-liners.

### SDF world files
- SDF version: `1.8`.
- Always include the six required plugins: `Physics`, `UserCommands`, `SceneBroadcaster`, `Contact`, `Sensors` (ogre2 render engine), `Imu`.
- Every `<model>` must have `<static>true</static>` for non-robot obstacles.
- Every `<model>` needs both `<collision>` and `<visual>` under the link — do not omit either.
- Use `<pose>X Y Z R P Yaw</pose>` (space-separated, not commas).
- Colour convention: walls = `0.65 0.65 0.65`, racks = `0.35 0.50 0.65`, pallets/wood = `0.55 0.40 0.25`, safety/warning = `0.90 0.75 0.10`.

### Launch files
- Python launch only (`.launch.py`). No XML launch files.
- World-specific launchers (`obstacle_sim.launch.py`, `warehouse_sim.launch.py`) are thin wrappers: declare arguments, delegate everything to `gazebo.launch.py` via `IncludeLaunchDescription`.
- Always pass all arguments through explicitly rather than relying on argument forwarding.
- Keep `generate_launch_description()` as the only public function.

### URDF / xacro
- Source of truth: `robot_description/urdf/robot.urdf.xacro`.
- Inertia is computed via xacro macros (`inertia_box`, `inertia_cylinder`, etc.) — do not hard-code inertia values.
- Gazebo plugins are declared inside `<gazebo>` blocks within the xacro, not in separate SDF files.
- Sensor topic names inside the URDF must match the bridge config in `gazebo.launch.py`.

### SLAM config
- `robot_slam/config/slam.yaml` is the single param file. Do not duplicate params in launch files.
- `base_frame` must be `base_footprint` (Nav2 convention).
- `scan_topic` must be `/scan` (after relay, not `/scan_raw`).

### Nav2 config
- `robot_navigation/config/nav2_params.yaml` is the single source for all Nav2 parameters. Do not inline Nav2 params inside launch files.
- Robot footprint is defined in both `local_costmap` and `global_costmap` sections — keep them in sync if the chassis dimensions change: `[[-0.464, -0.379], [-0.464, 0.379], [0.464, 0.379], [0.464, -0.379]]`.
- Velocity limits appear in two places: `controller_server.FollowPath` (DWB) and `velocity_smoother`. Keep them consistent.
- `navigation.launch.py` remaps `cmd_vel → cmd_vel_nav` for both `controller_server` and `behavior_server`, and remaps `cmd_vel_smoothed → cmd_vel` for `velocity_smoother`. Do not remove these remappings — without them Nav2 bypasses the smoother and sends unsmoothed commands directly to Gazebo.
- The `lifecycle_manager_navigation` node names list must exactly match the node `name:` fields declared in the launch file; a mismatch silently causes nodes to be left in `UNCONFIGURED`.

---

## Key Design Decisions

### Why scan_relay exists
Gazebo Harmonic's ray sensor bridge occasionally emits `LaserScan` messages with an empty `frame_id`. SLAM toolbox rejects frames with no ID. `scan_relay` subscribes to `/scan_raw`, sets `frame_id = lidar_link` if empty, and republishes as `/scan`. If the upstream bug is fixed, the relay becomes a no-op but does no harm.

### Why warehouse.sdf uses 3.5 m walls
The LiDAR has a 30 m range and is mounted low (~0.25 m). Tall walls ensure the sensor gets a return from the perimeter in all environments. The obstacle course uses 0.8 m walls because that scenario is intentionally open.

### Spawn position in warehouse_sim
Default spawn is `y = -6.5` (south end aisle), facing north (`yaw = 0`). This gives the robot a clear 2.75 m run before reaching the first rack row — enough space for slam_toolbox to initialise before the robot encounters structured features.

### Nav2 cmd_vel routing
Nav2 commands flow through a velocity smoother before reaching the robot to avoid jerky motion:

```
controller_server  ─┐
                     ├─→  cmd_vel_nav  →  velocity_smoother  →  cmd_vel  →  Gazebo
behavior_server    ─┘
```

Both `controller_server` and `behavior_server` are remapped to publish on `cmd_vel_nav` instead of `cmd_vel`. `velocity_smoother` subscribes to `cmd_vel_nav` and publishes to `cmd_vel`. The Gazebo bridge subscribes to `cmd_vel` unchanged.

### Nav2 lifecycle management
All seven Nav2 nodes (`bt_navigator`, `controller_server`, `smoother_server`, `planner_server`, `behavior_server`, `waypoint_follower`, `velocity_smoother`) are managed by `lifecycle_manager_navigation`. Adding a new managed node requires both adding the `Node(...)` entry in `navigation.launch.py` and appending its name to `lifecycle_manager`'s `node_names` list.

### Why NavFn planner (not Smac)
NavFn/Dijkstra was chosen as the global planner for reliability during initial integration. For kinodynamically-constrained paths in tight warehouse aisles, switching to `nav2_smac_planner::SmacPlannerLattice` would produce orientation-aware paths — swap the `GridBased.plugin` value in `nav2_params.yaml` when ready. Do not change both the planner and controller at the same time.

### Nav2 params do not belong in other packages
Do not put Nav2 costmap, controller, or planner parameters in `robot_slam` or `robot_simulation`. The single source of truth is `robot_navigation/config/nav2_params.yaml`.

---

## Topic & Frame Reference

| Topic | Message type | Publisher |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `velocity_smoother` (or teleop) |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `controller_server` / `behavior_server` |
| `/scan` | `sensor_msgs/LaserScan` | `scan_relay` |
| `/scan_raw` | `sensor_msgs/LaserScan` | `ros_gz_bridge` |
| `/odom` | `nav_msgs/Odometry` | `ros_gz_bridge` |
| `/imu` | `sensor_msgs/Imu` | `ros_gz_bridge` |
| `/joint_states` | `sensor_msgs/JointState` | `ros_gz_bridge` |
| `/clock` | `rosgraph_msgs/Clock` | `ros_gz_bridge` |
| `/map` | `nav_msgs/OccupancyGrid` | `slam_toolbox` |
| `/tf` | `tf2_msgs/TFMessage` | `robot_state_publisher` + `slam_toolbox` |
| `/plan` | `nav_msgs/Path` | `planner_server` |
| `/local_costmap/costmap` | `nav_msgs/OccupancyGrid` | `controller_server` |
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` | `planner_server` |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | action server (`bt_navigator`) |

| Frame | Parent | Publisher |
|---|---|---|
| `map` | — | `slam_toolbox` |
| `odom` | `map` | `slam_toolbox` |
| `base_footprint` | `odom` | `robot_state_publisher` |
| `base_link` | `base_footprint` | `robot_state_publisher` |
| `laser_link` | `base_link` | `robot_state_publisher` |
| `imu_link` | `base_link` | `robot_state_publisher` |

---

## Common Failure Modes

| Symptom | Likely cause | Fix |
|---|---|---|
| SLAM reports "no scan received" | `scan_relay` not running, or frame_id still empty | Check relay is launched; verify `/scan` topic publishes and `frame_id` is `lidar_link` |
| Robot sinks through floor | Wrong `z` spawn value | Keep `z ≥ 0.15`; robot centre is at ground level |
| TF lookup failure (odom→base_footprint) | `robot_state_publisher` not running, or `/joint_states` missing | Confirm bridge publishes `/joint_states` and `robot_state_publisher` is active |
| Gazebo starts but no robot visible | Spawn service timed out | Rebuild with `--symlink-install`, re-source, try again |
| `/scan` rate drops to 0 Hz | Gazebo render engine crash (ogre2) | Restart simulation; ensure GPU drivers are up to date |
| slam_toolbox in UNCONFIGURED state | `autostart:=true` not passed, or lifecycle events missed | Explicitly pass `autostart:=true` to `slam.launch.py` |
| Nav2 nodes stuck in UNCONFIGURED | Node name in `lifecycle_manager` list doesn't match `name:` in launch file | Cross-check the `node_names` list in `lifecycle_manager_navigation` against the `name=` field of each `Node(...)` call |
| Robot oscillates near goal | DWB `RotateToGoal` scale too high or `xy_goal_tolerance` too tight | Increase `xy_goal_tolerance` / `yaw_goal_tolerance` in `nav2_params.yaml` under `general_goal_checker` |
| Global plan goes through obstacles | Global costmap not inflated enough, or static layer not subscribed to `/map` yet | Wait for SLAM to publish at least one `/map` message before sending a Nav2 goal; check `inflation_radius` |
| `cmd_vel` not published by Nav2 | `velocity_smoother` remapping wrong, or node not in lifecycle manager | Verify `cmd_vel_nav` topic has messages (`ros2 topic hz /cmd_vel_nav`); check smoother remappings in `navigation.launch.py` |

---

## Adding a New World

1. Create `robot_simulation/worlds/<name>.sdf` following the existing SDF template (copy `obstacles.sdf` header for plugins/physics/lighting).
2. Create `robot_simulation/launch/<name>_sim.launch.py` as a thin wrapper around `gazebo.launch.py`.
3. Set a sensible default spawn pose in the wrapper (clear of all obstacles).
4. No changes to `CMakeLists.txt` are needed if the new files land in directories already covered by `install(DIRECTORY ...)` rules.

## Adding a New ROS Node

1. Place the script in `<package>/scripts/<node_name>` (no `.py` extension for executables) or `<package>/<package>/<node_name>.py` for module-style nodes.
2. Add it to `CMakeLists.txt` under `install(PROGRAMS ...)` or `install(TARGETS ...)`.
3. Declare any new dependencies in `package.xml` (`<exec_depend>` for runtime, `<build_depend>` for compile-time).
4. Rebuild the specific package: `colcon build --packages-select <package> --symlink-install`.
