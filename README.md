# isdc_autonomy

A ROS 2 C++ (`rclcpp`) autonomous drone mission controller and safety package, complete with a lightweight kinematic mock drone node, launch configuration, and Gazebo Sim (`gz-sim`) world (`mars_arena.sdf`).

## Overview

`isdc_autonomy` implements a closed-loop 3D velocity and heading controller using a finite-state machine (`TAKEOFF` → `FLY_TO_WAYPOINT` → `HOVER` → `RETURN_HOME` → `LAND`, plus `AVOID_OBSTACLE`) with battery failsafe, multi-level odometry watchdog, operator RTL/abort topics, and obstacle avoidance integration.

It includes:
- **`mission_controller`**: 20 Hz proportional velocity/yaw controller, safety watchdog, and mission state machine with `ControllerParams` refreshed from live ROS 2 parameters.
- **`mock_drone`**: 50 Hz kinematic drone simulator (position + yaw orientation) for testing without Gazebo.
- **`launch/mission.launch.py`**: Launch file to start both `mock_drone` and `mission_controller`.
- **`worlds/mars_arena.sdf`**: Gazebo Sim (SDF 1.8) world with a simplified drone model (`isdc_drone`).

## Package Structure

```text
mission_pkg/
├── CMakeLists.txt             # Build and install configuration
├── package.xml                # ROS 2 package manifest and dependencies
├── include/
│   └── isdc_autonomy/         # Header directory
├── launch/
│   └── mission.launch.py      # Launch file for mock_drone & mission_controller
├── src/
│   ├── mission_controller.cpp # Autonomous mission state machine, safety & P-controller
│   └── mock_drone.cpp         # Lightweight 50 Hz kinematic drone simulator
└── worlds/
    └── mars_arena.sdf         # Gazebo Sim world and drone model definition
```

## Architecture & Topics

### `mission_controller` (`src/mission_controller.cpp`)

- **Node name:** `mission_controller`
- **Control rate:** `50ms` wall timer (20 Hz)
- **Publishes:**
  - `/cmd_vel` (`geometry_msgs::msg::TwistStamped`, `frame_id = "odom"`)
- **Subscribes:**
  - `/odom` (`nav_msgs::msg::Odometry`) — position and yaw extraction
  - `/battery` (`sensor_msgs::msg::BatteryState`) — battery percentage in `[0.0, 1.0]`
  - `/return_home` (`std_msgs::msg::Bool`) — operator RTL request
  - `/mission_abort` (`std_msgs::msg::Bool`) — mission abort (triggers `RETURN_HOME`)
  - `/obstacle_detected` (`std_msgs::msg::Bool`) — triggers `AVOID_OBSTACLE` and resumes `resume_state_` when cleared

### Tunable ROS 2 Parameters (`ControllerParams`)

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `kp` | `1.2` | Proportional gain for linear `x, y, z` velocity |
| `kp_yaw` | `1.5` | Proportional gain for angular `z` (yaw) rate |
| `max_speed` | `1.0` | Maximum linear velocity per axis ($\text{m/s}$) |
| `max_yaw_rate` | `1.0` | Maximum yaw rotation rate ($\text{rad/s}$) |
| `takeoff_alt` | `2.0` | Target altitude during `TAKEOFF` and `RETURN_HOME` ($\text{m}$) |
| `hover_duration` | `3.0` | Dwell time at each waypoint ($\text{s}$) |
| `waypoint_tolerance` | `0.15` | Arrival tolerance for mission waypoints ($\text{m}$) |
| `home_tolerance` | `0.5` | Arrival tolerance for home waypoint ($\text{m}$) |
| `freeze_timeout` | `0.5` | Odometry age threshold for `FREEZE` ($\text{s}$) |
| `hover_timeout` | `1.0` | Odometry age threshold for `HOVER` ($\text{s}$) |
| `emergency_timeout` | `3.0` | Odometry age threshold for `EMERGENCY_LAND` ($\text{s}$) |

### Safety & Failsafe Logic

- **Odometry Watchdog (`FailsafeLevel`):**
  - `< freeze_timeout`: `NONE` (normal control)
  - `< hover_timeout`: `FREEZE` (commands zero velocity, logs warning)
  - `< emergency_timeout`: `HOVER` (commands zero velocity, logs stale odometry)
  - `>= emergency_timeout`: `EMERGENCY_LAND` (transitions to `LAND` with vertical descent)
- **Battery Failsafe:**
  - Waits for valid battery data (`0.0 <= msg.percentage <= 1.0`) before evaluating thresholds.
  - `< 15%`: transitions immediately to `LAND`.
  - `< 30%`: transitions to `RETURN_HOME`.
- **Obstacle Avoidance:**
  - When `/obstacle_detected` is `true` (and state is not `LAND`, `RETURN_HOME`, or `AVOID_OBSTACLE`), saves `resume_state_` and enters `AVOID_OBSTACLE` (zero velocity).
  - Resumes `resume_state_` automatically once `/obstacle_detected` becomes `false`.

## Build & Run

```bash
cd ~/autonomous_drone_ws
colcon build --packages-select isdc_autonomy
source install/setup.bash
ros2 launch isdc_autonomy mission.launch.py
```
