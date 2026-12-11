# isdc_autonomy

A ROS 2 C++ (`rclcpp`) autonomous drone waypoint mission controller package, complete with a lightweight kinematic mock drone node for standalone testing and a Gazebo Sim (`gz-sim`) SDF world (`mars_arena.sdf`).

## Overview

`isdc_autonomy` implements a closed-loop 3D velocity controller using a finite-state machine (`TAKEOFF` → `FLY_TO_WAYPOINT` → `HOVER` → `LAND`) to fly a drone through a rectangular waypoint pattern, hover at each waypoint, and land safely.

It includes:
- **`mission_controller`**: 20 Hz proportional velocity controller and mission state machine.
- **`mock_drone`**: 50 Hz kinematic drone simulator for testing without Gazebo.
- **`worlds/mars_arena.sdf`**: Gazebo Sim (SDF 1.8) world with a simplified drone model (`isdc_drone`) configured with velocity control and odometry plugins.

## Package Structure

```text
isdc_autonomy/
├── CMakeLists.txt             # Build configuration for mission_controller and mock_drone
├── package.xml                # ROS 2 package manifest and dependencies
├── include/
│   └── isdc_autonomy/         # Header directory (currently unused)
├── src/
│   ├── mission_controller.cpp # Autonomous mission state machine & P-controller
│   └── mock_drone.cpp         # Lightweight 50 Hz kinematic drone simulator
└── worlds/
    └── mars_arena.sdf         # Gazebo Sim world and drone model definition
```

## Architecture & How Everything Works

### Node & Topic Graph

```text
+--------------------+   geometry_msgs/TwistStamped    +------------+
|                    | ------------------------------> |            |
| mission_controller |          topic: /cmd_vel        | mock_drone |
|     (20 Hz)        | <------------------------------ |  (50 Hz)   |
+--------------------+       nav_msgs/Odometry         +------------+
                                topic: /odom
```

### 1. `mission_controller` (`src/mission_controller.cpp`)

- **Node name:** `mission_controller`
- **Subscribes to:** `/odom` (`nav_msgs::msg::Odometry`, QoS depth `10`)
- **Publishes to:** `/cmd_vel` (`geometry_msgs::msg::TwistStamped`, QoS depth `10`, `frame_id = "odom"`)
- **Control rate:** `50ms` wall timer (20 Hz)

#### Safety & Control Law
- **Odometry guard:** `control_loop()` returns immediately until at least one `/odom` message has been received (`has_odom_ == true`), preventing blind velocity commands.
- **Proportional controller:** Computes velocity commands per axis as:
  $$v = \text{clamp}(k_p \cdot \text{error},\ -v_{\max},\ v_{\max})$$
  with $k_p = 1.2$ and $v_{\max} = 1.0\text{ m/s}$.

#### Mission State Machine

```text
  [TAKEOFF] ──(|2.0 - z| < 0.1)──> [FLY_TO_WAYPOINT]
                                       │        ▲
                 (all |error| < 0.1)   ▼        │ (more waypoints)
                                    [HOVER] ────┘
                                       │
                        (3.0s elapsed & last waypoint)
                                       ▼
                                    [LAND] ──(z < 0.1)──> [Mission Complete (timer cancelled)]
```

1. **`TAKEOFF`**: Commands vertical velocity to reach `z = 2.0` m. Transitions to `FLY_TO_WAYPOINT` when `|2.0 - current_z_| < 0.1`.
2. **`FLY_TO_WAYPOINT`**: Flies sequentially through the 4 waypoints defined in `waypoints_`:
   - `(5.0, 0.0, 2.0)`
   - `(5.0, 3.0, 2.0)`
   - `(0.0, 3.0, 2.0)`
   - `(0.0, 0.0, 2.0)`
   Transitions to `HOVER` when `|error_x| < 0.1`, `|error_y| < 0.1`, and `|error_z| < 0.1`.
3. **`HOVER`**: Commands zero linear velocity `(0.0, 0.0, 0.0)` for `3.0` seconds (logging position every `1000` ms). Afterward, increments `current_wp_idx_` and either proceeds to the next waypoint or switches to `LAND`.
4. **`LAND`**: Commands descent toward `z = 0.0` m. Once `current_z_ < 0.1`, zeroes `cmd.twist.linear.z`, logs `"Landed! Mission Complete."`, and cancels the control timer.

### 2. `mock_drone` (`src/mock_drone.cpp`)

- **Node name:** `mock_drone`
- **Subscribes to:** `/cmd_vel` (`geometry_msgs::msg::TwistStamped`, QoS depth `10`)
- **Publishes to:** `/odom` (`nav_msgs::msg::Odometry`, QoS depth `10`, `frame_id = "odom"`)
- **Simulation rate:** `20ms` wall timer (50 Hz, `dt = 0.02` s)
- **Dynamics:** Simple Euler integration of commanded linear velocities:
  - `x += vx * dt`
  - `y += vy * dt`
  - `z = max(0.0, z + vz * dt)` (clamped at ground level `z = 0.0`)

### 3. `worlds/mars_arena.sdf`

An SDF 1.8 Gazebo Sim world (`mars_arena`) containing:
- **Physics:** `max_step_size = 0.001`, `real_time_factor = 1.0`
- **System plugins:** `Physics`, `UserCommands`, `SceneBroadcaster`
- **Environment:** Directional `sun` light and a `50 x 50` `ground_plane`
- **Drone model (`isdc_drone`):**
  - Spawned at `(0, 0, 0.1)` with a `0.35 x 0.35 x 0.1` box `base_link` (`mass = 1.5`, `gravity = false`)
  - `gz::sim::systems::VelocityControl` listening on `/cmd_vel`
  - `gz::sim::systems::OdometryPublisher` publishing `/odom` (`odom_frame = odom`, `robot_base_frame = base_link`)

## Dependencies

- ROS 2 (`rclcpp`)
- `geometry_msgs`
- `nav_msgs`
- `ament_cmake` (build tool)
- `ament_lint_auto`, `ament_lint_common` (testing/linting)
- *(Optional, for SDF simulation)* Gazebo Sim (`gz sim`) and `ros_gz_bridge`

## Setup & Build

1. **Source your ROS 2 installation** (replace `<distro>` with your installed ROS 2 distribution, e.g., `humble` or `jazzy`):
   ```bash
   source /opt/ros/<distro>/setup.bash
   ```

2. **Build the package with `colcon`:**
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select isdc_autonomy
   ```

3. **Source the workspace overlay:**
   ```bash
   source ~/ros2_ws/install/setup.bash
   ```

> **Note:** Check `CMakeLists.txt` if CMake reports a syntax error on the final line—ensure there are no stray characters after `install(...)`.

## Running the Mission

### Option A: Standalone with `mock_drone` (Recommended for quick testing)

Open two terminals (with ROS 2 and `~/ros2_ws/install/setup.bash` sourced in each):

**Terminal 1 — Start the mock drone:**
```bash
ros2 run isdc_autonomy mock_drone
```

**Terminal 2 — Start the mission controller:**
```bash
ros2 run isdc_autonomy mission_controller
```

### Option B: With Gazebo Sim (`mars_arena.sdf`)

1. Launch Gazebo Sim with the world file:
   ```bash
   gz sim ~/ros2_ws/src/isdc_autonomy/worlds/mars_arena.sdf
   ```
2. Bridge `/cmd_vel` and `/odom` between Gazebo and ROS 2 using `ros_gz_bridge` (`parameter_bridge`), then run `mission_controller`:
   ```bash
   ros2 run isdc_autonomy mission_controller
   ```

### Useful Inspection Commands

```bash
# Monitor velocity commands
ros2 topic echo /cmd_vel

# Monitor drone odometry
ros2 topic echo /odom

# Check node graph
ros2 node list
```
