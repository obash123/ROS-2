#!/usr/bin/env python3
"""
Drive the robot to one goal in the map and report the result.

    ros2 run rosmaster_obstacle_course go_to_goal.py 5.25 0.0
    ros2 run rosmaster_obstacle_course go_to_goal.py 0.0 0.0 180
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('x', type=float, help='metres, forward from the start')
    parser.add_argument('y', type=float, help='metres, left of the start')
    parser.add_argument('yaw', type=float, nargs='?', default=0.0, help='final heading in degrees')
    args = parser.parse_args()

    rclpy.init()
    navigator = BasicNavigator()
    navigator.set_parameters([Parameter('use_sim_time', value=True)])
    # The launch file already localizes the robot at its spawn pose. Waiting on
    # map_server instead of the default (amcl) stops BasicNavigator from resetting
    # the robot's estimated pose to (0, 0) every time this script runs.
    navigator.waitUntilNav2Active(localizer='map_server')

    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp = navigator.get_clock().now().to_msg()
    goal.pose.position.x = args.x
    goal.pose.position.y = args.y
    goal.pose.orientation.z = math.sin(math.radians(args.yaw) / 2)
    goal.pose.orientation.w = math.cos(math.radians(args.yaw) / 2)
    navigator.goToPose(goal)

    last = None
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            seconds = feedback.navigation_time.sec
            if seconds != last and seconds % 2 == 0:
                last = seconds
                p = feedback.current_pose.pose.position
                print(f'{seconds:3d}s  at ({p.x:5.2f}, {p.y:5.2f})  '
                      f'{feedback.distance_remaining:.2f} m left', flush=True)

    result = navigator.getResult()
    print('Result:', result.name, flush=True)
    rclpy.shutdown()
    return 0 if result == TaskResult.SUCCEEDED else 1


if __name__ == '__main__':
    sys.exit(main())
