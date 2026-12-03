
# RoboNav — Autonomous Robot Navigation & Mission Control

A modular ROS 2 robotics project for learning autonomous
navigation, robot communication, monitoring, and mission
management.

## Technology Stack

- Python
- ROS 2 Jazzy
- Ubuntu 24.04
- Turtlesim
- Colcon

## Project Architecture

- robonav_control: Robot control and navigation algorithms
- robonav_interfaces: Custom ROS 2 interfaces
- robonav_monitoring: Robot telemetry and state monitoring

## Development Roadmap

- [x] Independent ROS 2 workspace
- [x] Publishers and subscribers
- [x] Parameters and validation
- [x] Custom messages and monitoring
- [ ] Closed-loop autonomous navigation testing
- [ ] Custom services and service clients
- [ ] Actions and mission cancellation
- [ ] Executors and callback groups
- [ ] Launch files and YAML configuration
- [ ] Quality of Service (QoS)
- [ ] Rosbag recording and playback
- [ ] Automated testing
- [ ] Multi-robot architecture

## Build

    colcon build --symlink-install
    source install/setup.bash

## Project Status

Under active development as a hands-on ROS 2 and
autonomous robotics learning project.

