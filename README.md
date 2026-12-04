# RoboNav — Autonomous Robot Navigation & Mission Control

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Python](https://img.shields.io/badge/Python-3.12-3776AB)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420)
![Simulation](https://img.shields.io/badge/Simulation-Turtlesim-16A34A)

A modular ROS 2 project implementing closed-loop point-to-point navigation, robot telemetry, runtime configuration, and mission management interfaces for a simulated mobile robot.

## Overview

RoboNav explores how the components of a robotic software system communicate and work together. A controller receives position feedback from Turtlesim, computes velocity commands using proportional control, and drives the robot toward a configured destination. Independent monitoring and mission-client packages provide observation and control without duplicating navigation logic.

**Current milestone:** Functional parameter-driven navigation and service-based robot management. A custom action interface and action server with goal validation are implemented; action-driven movement, feedback and cancellation are not yet connected.

## Features

- Closed-loop navigation using pose feedback, Euclidean distance, heading error and proportional control.
- Runtime-adjustable goals, speed limits, controller gains and goal tolerance, with parameter validation.
- Custom robot telemetry with position, orientation, reported velocity and state.
- Robot status, stop and asynchronous simulator reset services.
- Python service clients with service discovery and response timeouts.
- Custom navigation action interface with goal acceptance/rejection and an initial result handler.
- Modular Python packages, generated ROS 2 interfaces and incremental Git history.

## System architecture

```mermaid
flowchart TD
    CLI[ROS 2 CLI / Operator]
    M[Mission service client]
    C[Robot controller]
    N[Navigation algorithm]
    T[Turtlesim]
    R[Robot monitor]
    CLI -->|Parameters / action goal| C
    CLI --> M
    M -->|Status / stop / reset services| C
    C -->|Service response| M
    C -->|Pose and configuration| N
    N -->|Calculated velocities| C
    C -->|/turtle1/cmd_vel| T
    T -->|/turtle1/pose| C
    C -->|/robot_status| R
    C -->|Async /reset service| T
```

The control timer runs at approximately 10 Hz; telemetry is published at approximately 1 Hz once pose data is available. The navigation module is independent of ROS communication, making the mathematical logic easier to test in isolation.

## Repository structure

```text
robonav-ros2/
├── src/
│   ├── robonav_control/
│   │   └── robonav_control/
│   │       ├── robot_controller.py
│   │       └── navigation.py
│   ├── robonav_interfaces/
│   │   ├── msg/RobotStatus.msg
│   │   ├── srv/GetRobotStatus.srv
│   │   ├── action/NavigateToGoal.action
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── robonav_monitoring/
│   │   └── robonav_monitoring/robot_monitor.py
│   └── robonav_mission/
│       └── robonav_mission/service_client.py
├── .gitignore
└── README.md
```

| Package | Responsibility |
| --- | --- |
| `robonav_control` | Control loop, navigation, parameters, services and action server |
| `robonav_interfaces` | Shared custom messages, services and actions |
| `robonav_monitoring` | Telemetry and robot-state transition logging |
| `robonav_mission` | Python clients for status, stop and reset operations |

## Prerequisites and installation

- Ubuntu 24.04 (native or WSL2 with GUI support)
- ROS 2 Jazzy, Python 3.12, Git, colcon and rosdep
- Turtlesim and optionally RQT Graph

Install ROS 2 Jazzy first using the [official installation guide](https://docs.ros.org/en/jazzy/Installation.html). With the ROS package repository configured:

```bash
sudo apt update
sudo apt install ros-jazzy-turtlesim ros-jazzy-rqt-graph python3-colcon-common-extensions python3-rosdep
source /opt/ros/jazzy/setup.bash
git clone https://github.com/M-adeelnasir/robonav-ros2.git
cd robonav-ros2
```

If rosdep has not been initialized on your machine, run `sudo rosdep init` once. Then install package dependencies and build:

```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
```

The workspace should build four packages. Run `colcon list` to inspect them. In each new terminal, source `/opt/ros/jazzy/setup.bash`, change to the cloned repository, and source `install/setup.bash` before running custom nodes.

## Run the system

Open three terminals with the workspace environment sourced:

```bash
# Terminal 1: simulator
ros2 run turtlesim turtlesim_node
```

```bash
# Terminal 2: controller
ros2 run robonav_control robot_controller
```

```bash
# Terminal 3: monitor
ros2 run robonav_monitoring robot_monitor
```

The robot starts with movement disabled. Use a fourth sourced terminal for the following commands.

### Demo 1: Navigate to a destination

```bash
ros2 param set /robot_controller enabled false
ros2 param set /robot_controller goal_x 8.0
ros2 param set /robot_controller goal_y 7.0
ros2 param set /robot_controller enabled true
```

The robot should rotate toward the goal, move forward, slow down near the target and stop within the configured tolerance. The monitor reports states such as `DISABLED`, `IDLE`, `MOVING` and `GOAL_REACHED`.

Disable navigation before changing both goal coordinates to avoid moving toward a partially updated goal.

### Demo 2: Manage the robot using Python clients

```bash
ros2 run robonav_mission service_client status
ros2 run robonav_mission service_client stop
ros2 run robonav_mission service_client reset
```

The status command reports the latest stored pose, current destination, remaining distance and goal completion. Stop disables navigation and publishes zero velocity. Reset disables movement, calls Turtlesim's reset service and clears the stored pose; the goal and controller configuration are retained.

Equivalent ROS 2 CLI calls:

```bash
ros2 service call /get_robot_status robonav_interfaces/srv/GetRobotStatus '{}'
ros2 service call /stop_robot std_srvs/srv/Trigger '{}'
ros2 service call /reset_robot std_srvs/srv/Trigger '{}'
```

### Demo 3: Test action goal validation

Disable parameter-based navigation first and wait for pose data:

```bash
ros2 param set /robot_controller enabled false
ros2 action send_goal /navigate_to_goal robonav_interfaces/action/NavigateToGoal '{target_x: 8.0, target_y: 7.0}'
ros2 action send_goal /navigate_to_goal robonav_interfaces/action/NavigateToGoal '{target_x: 100.0, target_y: 100.0}'
```

Expected behavior: the first goal is accepted and then deliberately returns an `ABORTED` result because action-based movement is not connected yet. The second goal is rejected because it lies outside the permitted navigation area. Neither command starts an action-driven movement mission at this milestone.

## Navigation algorithm

The controller computes the following from the current pose `(x, y, theta)` and goal `(goal_x, goal_y)`:

```text
dx = goal_x - x
dy = goal_y - y
distance = hypot(dx, dy)
target_angle = atan2(dy, dx)
heading_error = atan2(sin(target_angle - theta), cos(target_angle - theta))
```

When the goal is outside the configured tolerance:

- Angular velocity is `angular_gain * heading_error`, clamped to the angular speed limit.
- If the absolute heading error exceeds 0.2 radians (about 11.46 degrees), linear velocity is zero while the robot rotates.
- Otherwise, linear velocity is `min(max_linear_speed, linear_gain * distance)`.
- Both commands become zero when the remaining distance is within the goal tolerance.

This is feedback-based proportional control for an obstacle-free 2D environment, not global path planning or SLAM.

## ROS 2 communication interfaces

| Topic | Type | Direction |
| --- | --- | --- |
| `/turtle1/pose` | `turtlesim/msg/Pose` | Simulator → controller |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Controller → simulator |
| `/robot_status` | `robonav_interfaces/msg/RobotStatus` | Controller → monitor |

| Service | Type | Purpose |
| --- | --- | --- |
| `/get_robot_status` | `robonav_interfaces/srv/GetRobotStatus` | Request telemetry and navigation status |
| `/stop_robot` | `std_srvs/srv/Trigger` | Disable navigation and publish zero velocity |
| `/reset_robot` | `std_srvs/srv/Trigger` | Reset simulation and navigation state |
| `/reset` | `std_srvs/srv/Empty` | Built-in Turtlesim service used by the controller |

| Action | Type | Status |
| --- | --- | --- |
| `/navigate_to_goal` | `robonav_interfaces/action/NavigateToGoal` | Goal validation and placeholder execution result |

Custom action contract: goal contains target coordinates; result contains success, message, final coordinates and remaining distance; feedback schema contains pose, remaining distance and percentage progress. The feedback schema is defined but not published by the current action server.

## Runtime configuration

| Parameter | Default | Accepted values |
| --- | --- | --- |
| `goal_x` | `8.0` | 0.5–10.5 |
| `goal_y` | `7.0` | 0.5–10.5 |
| `max_linear_speed` | `2.0` | 0.1–3.0 |
| `max_angular_speed` | `1.5` | 0.1–3.0 |
| `linear_gain` | `1.0` | 0.1–5.0 |
| `angular_gain` | `4.0` | 0.1–10.0 |
| `goal_tolerance` | `0.1` | 0.01–0.5 |
| `enabled` | `false` | Boolean |

Positions and linear velocities use Turtlesim simulation units; angles use radians. The limits are project-specific, not certified safety limits.

```bash
ros2 param list /robot_controller
ros2 param get /robot_controller max_linear_speed
ros2 param set /robot_controller max_linear_speed 0.5
ros2 param dump /robot_controller
```

## Debugging and verification

```bash
ros2 node list
ros2 topic list
ros2 topic info /robot_status
ros2 topic echo /robot_status
ros2 topic hz /turtle1/cmd_vel
ros2 topic hz /robot_status
ros2 service list
ros2 action list -t
rqt_graph
```

Manual verification scenarios include navigation to several goals, invalid parameter rejection, stop and reset operations, service-unavailable handling and valid/invalid action goal requests. Automated navigation tests and performance benchmarks are future work.

## Development roadmap

- [x] ROS 2 workspace, packages, publishers, subscribers and timers
- [x] Dynamic parameters and validation
- [x] Custom messages and telemetry monitoring
- [x] Closed-loop proportional navigation
- [x] Custom and standard services, asynchronous reset and Python clients
- [x] Custom action definition, action server and goal validation
- [ ] Connect actions to navigation execution and progress feedback
- [ ] Action cancellation, failure handling and concurrent mission protection
- [ ] Launch files, YAML configuration and executor improvements
- [ ] QoS experiments, rosbag recording and automated tests
- [ ] Gazebo, URDF, TF2, RViz, sensor fusion, SLAM and Nav2 integration

## Current limitations

- Single simulated robot in an obstacle-free environment; no physical hardware or obstacle avoidance.
- Uses simulator pose directly; no odometry estimation, localization or sensor fusion.
- Action execution is a placeholder, with no active-mission feedback or cancellation implementation.
- Reset affects the entire Turtlesim simulation. The server-side reset call has no response deadline if the simulator becomes unavailable after the request is sent.
- Stop is a software-level command, not a physical emergency-stop system.

## Author and learning resources

Developed by [Adeel Nasir](https://github.com/M-adeelnasir) as a hands-on robotics software engineering project alongside an M.Sc. in Artificial Intelligence & Robotics at the University of Technology Nuremberg.

Reference: [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/) and [ROS 2 tutorials](https://docs.ros.org/en/jazzy/Tutorials.html).

The package manifests declare Apache-2.0 licensing; refer to the package-level license files for details.
