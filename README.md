# ROSMASTER X3 — ROS2 Navigation Simulation

Simulation and navigation experimentation for the Yahboom ROSMASTER X3 mecanum-wheeled robot, built on ROS2 Jazzy and Gazebo (Harmonic).

## Overview

This project builds on [automaticaddison/yahboom_rosmaster](https://github.com/automaticaddison/yahboom_rosmaster), a ROS2 Jazzy simulation package for the ROSMASTER X3, extending it with a custom obstacle course environment for testing autonomous navigation.

## What's in this repo

- `obstacle_course.world` — a custom Gazebo world with two obstacle sections:
  - A **box gauntlet**: four staggered cardboard boxes requiring active route-planning around them
  - A **cylinder slalom**: five more tightly-spaced poles requiring precise maneuvering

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
- [ ] Nav2 (AMCL + costmaps + planner) integration for autonomous navigation — **in progress**
- [ ] Scripted multi-waypoint autonomous run through the full course
- [ ] Recorded demo

## Running it

```bash
# Launch the simulation with the custom obstacle course
ros2 launch yahboom_rosmaster_gazebo yahboom_rosmaster.gazebo.launch.py world_file:=obstacle_course.world

# Drive manually (in a separate terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/mecanum_drive_controller/cmd_vel -p stamped:=true
```

## Acknowledgments

Built on top of the excellent [yahboom_rosmaster](https://github.com/automaticaddison/yahboom_rosmaster) ROS2 package.
