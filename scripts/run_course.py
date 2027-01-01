#!/usr/bin/env python3
"""Drive the ROSMASTER X3 through the whole obstacle course with one command.

Start the simulation and Nav2 first, then in another terminal:

    ros2 run rosmaster_obstacle_course run_course.py          start -> finish
    ros2 run rosmaster_obstacle_course run_course.py --back   finish -> start

Press Ctrl+C to stop the robot.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

# Places to visit, in order: (name, x, y) in metres in the map frame.
# The map origin is where the robot spawns, so these match the positions in
# obstacle_course.world. Each waypoint sits beside an obstacle, on its open side.
START = ('start', 0.0, 0.0)
WAYPOINTS = [
    ('box 1', 1.5, -0.25),      # box 1 is at y = +0.4, so pass below it
    ('box 2', 2.5, 0.25),       # box 2 is at y = -0.4, so pass above it
    ('box 3', 3.5, -0.25),
    ('box 4', 4.5, 0.25),
    ('pole 1', 6.0, -0.25),     # the poles alternate the same way
    ('pole 2', 6.8, 0.25),
    ('pole 3', 7.6, -0.25),
    ('pole 4', 8.4, 0.25),
    ('finish', 9.2, 0.45),      # beside the finish marker, not on top of it
]
ATTEMPTS = 2                    # tries per waypoint before giving up


def make_pose(navigator, x, y, yaw):
    """Turn x, y and a heading (radians) into the message Nav2 expects."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    # A rotation about the vertical axis, written as a quaternion.
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


def drive_to(navigator, pose):
    """Send one goal, wait for it to end, and return True if it was reached."""
    if navigator.goToPose(pose) is False:       # Nav2 refused the goal
        return False
    while not navigator.isTaskComplete():
        pass                                    # each check waits up to 0.1 s
    return navigator.getResult() == TaskResult.SUCCEEDED


def run(navigator, route, yaw):
    """Visit every waypoint in order. Stop at the first one that fails."""
    started = time.monotonic()
    for number, (name, x, y) in enumerate(route, start=1):
        for attempt in range(1, ATTEMPTS + 1):
            print(f'[{number}/{len(route)}] {name}: going to ({x}, {y}), try {attempt}')
            if drive_to(navigator, make_pose(navigator, x, y, yaw)):
                break
            navigator.clearAllCostmaps()        # forget stale obstacles, try again
        else:
            print(f'STOPPED: could not reach {name}')
            return False
    print(f'COURSE COMPLETE in {time.monotonic() - started:.1f} s')
    return True


def main():
    parser = argparse.ArgumentParser(description='Autonomous obstacle course run')
    parser.add_argument('--back', action='store_true', help='drive finish to start')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    route, yaw = WAYPOINTS, 0.0
    if args.back:
        route, yaw = WAYPOINTS[-2::-1] + [START], math.pi

    # Leave Ctrl+C to Python, so ROS is still running when we cancel the goal.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    navigator = BasicNavigator()
    navigator.set_parameters([Parameter('use_sim_time', value=True)])  # Gazebo's clock
    finished = False
    try:
        # Nav2's config already tells AMCL where the robot starts. By default this
        # call would tell it again, which is wrong if the robot has since moved.
        # Waiting on map_server instead of amcl skips that, so --back works.
        navigator.waitUntilNav2Active(localizer='map_server')
        finished = run(navigator, route, yaw)
    except KeyboardInterrupt:
        print('Stopping the robot')
        if navigator.result_future:
            navigator.cancelTask()
    finally:
        navigator.destroy_node()
        rclpy.try_shutdown()
    return 0 if finished else 1


if __name__ == '__main__':
    sys.exit(main())
