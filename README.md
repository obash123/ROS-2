# ROSMASTER X3 — ROS2 Navigation Simulation

Simulation and navigation experimentation for the Yahboom ROSMASTER X3 mecanum-wheeled robot, built on ROS2 Jazzy and Gazebo (Harmonic).

![The simulated robot driving autonomously between the boxes and poles in Gazebo](docs/demo.gif)

*An autonomous run of `run_course.py` in Gazebo, shown at 4x speed. This run reached all nine waypoints in 66.5 s.*

## Overview

This project builds on [automaticaddison/yahboom_rosmaster](https://github.com/automaticaddison/yahboom_rosmaster), a ROS2 Jazzy simulation package for the ROSMASTER X3, extending it with a custom obstacle course environment for testing autonomous navigation.

## What's in this repo

This repo is a ROS 2 package named `rosmaster_obstacle_course`.

- `obstacle_course.world`: a custom Gazebo world with two obstacle sections:
  - A **box gauntlet**: four staggered cardboard boxes requiring active route-planning around them
  - A **cylinder slalom**: five more tightly-spaced poles requiring precise maneuvering
- `launch/obstacle_course.launch.py`: starts Gazebo, the robot, localization, Nav2 and RViz
- `config/nav2_params.yaml`: Nav2 settings for the X3, with comments
- `maps/`: the map AMCL localizes against, drawn from the world file by `scripts/generate_map.py`
- `scripts/run_course.py`: drives the whole course autonomously
- `scripts/go_to_goal.py`: drives to one goal

## Environment

- **OS:** Ubuntu 24.04 LTS
- **ROS2:** Jazzy Jalisco
- **Simulator:** Gazebo Harmonic (`gz sim`)
- **Robot:** Yahboom ROSMASTER X3 (mecanum drive, holonomic)

## Progress

- [x] Workspace built, robot spawns and simulates correctly
- [x] Full teleoperation control verified, including holonomic strafing
- [x] Custom obstacle course world designed and tested
- [x] SLAM mapping of the obstacle course completed (`slam_toolbox`), map saved for reuse
- [x] Nav2 (AMCL + costmaps + planner) integration for autonomous navigation
- [x] Scripted multi-waypoint autonomous run through the full course
- [x] Recorded demo

## Running it

You need [yahboom_rosmaster](https://github.com/automaticaddison/yahboom_rosmaster) built in `~/ros2_ws`, and this repo cloned anywhere inside `~/ros2_ws`.

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander
cd ~/ros2_ws
colcon build --symlink-install --packages-select rosmaster_obstacle_course
source install/setup.bash

# Terminal 1: simulation, Nav2 and RViz. Wait for "Managed nodes are active".
ros2 launch rosmaster_obstacle_course obstacle_course.launch.py

# Terminal 2: drive the whole course, or go to a single point (x, y in metres)
ros2 run rosmaster_obstacle_course run_course.py
ros2 run rosmaster_obstacle_course go_to_goal.py 5.25 0.0
```

Add `map:=/path/to/map.yaml` to the launch command to use your own SLAM map.

To drive manually instead:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/mecanum_drive_controller/cmd_vel -p stamped:=true
```

## How it works

```
lidar ─────────► AMCL ──────► map -> odom ─────────────┐
wheel odometry ─────────────► odom -> base_footprint ──┤
                                                       ▼
goal ─► behavior tree ─► planner (path) ─► MPPI controller (velocity)
                                                       │
        wheels ◄─ collision monitor ◄─ velocity smoother
```

- **Wheel odometry, no EKF.** The upstream EKF under-reported sideways motion by about a third and could diverge, so Nav2 uses the mecanum controller's odometry directly.
- **No denoise layer in the costmaps.** A pole is 3 cm wide and fills one map cell, so that filter would erase it.
- **Waypoints make it weave.** Given one far goal, the planner takes the safer route around the whole course.

## Acknowledgments

Built on top of the excellent [yahboom_rosmaster](https://github.com/automaticaddison/yahboom_rosmaster) ROS2 package.
