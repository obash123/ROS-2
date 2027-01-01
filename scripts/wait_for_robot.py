#!/usr/bin/env python3
"""
Exit once the simulated robot is ready for Nav2.

Ready means that lidar scans, wheel odometry and the odom -> base_footprint
transform are all arriving. Wheel odometry is checked on its own because the EKF
already publishes the transform from the IMU before the wheel controller is up.
The launch file starts Nav2 when this exits, so a slow Gazebo start cannot make
Nav2 give up.
"""
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

NEEDED = ('/scan', '/mecanum_drive_controller/odom', 'odom->base_footprint')


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_robot')
    log = node.get_logger()
    buffer = Buffer()
    TransformListener(buffer, node)
    received = set()
    for topic, msg_type in (('/scan', LaserScan), ('/mecanum_drive_controller/odom', Odometry)):
        node.create_subscription(msg_type, topic, lambda _, t=topic: received.add(t),
                                 qos_profile_sensor_data)

    start = last_log = time.monotonic()
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        if buffer.can_transform('odom', 'base_footprint', Time()):
            received.add('odom->base_footprint')
        missing = [name for name in NEEDED if name not in received]
        if not missing:
            log.info('Robot is ready, starting Nav2')
            return 0
        if time.monotonic() - last_log > 5.0:
            last_log = time.monotonic()
            log.info(f'{last_log - start:.0f}s: still waiting for {", ".join(missing)}')
    return 1


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(1)
