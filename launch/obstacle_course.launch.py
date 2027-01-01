"""
Start the obstacle course: Gazebo, the robot, localization, Nav2 and RViz.

    ros2 launch rosmaster_obstacle_course obstacle_course.launch.py

Order of events:
    1. Gazebo loads the course and spawns the robot (yahboom_rosmaster_gazebo).
    2. The wheel controller starts and publishes odometry (odom -> base_footprint).
    3. wait_for_robot.py waits until lidar and odometry are flowing.
    4. The Nav2 nodes start, and the lifecycle manager activates them in order.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# (package, executable, remappings). The lifecycle manager starts them in this order.
CMD_VEL_TO_SMOOTHER = [('cmd_vel', 'cmd_vel_nav')]
NAV2_NODES = [
    ('nav2_map_server', 'map_server', []),
    ('nav2_amcl', 'amcl', []),
    ('nav2_controller', 'controller_server', CMD_VEL_TO_SMOOTHER),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', CMD_VEL_TO_SMOOTHER),
    ('nav2_velocity_smoother', 'velocity_smoother', CMD_VEL_TO_SMOOTHER),
    ('nav2_collision_monitor', 'collision_monitor', []),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_waypoint_follower', 'waypoint_follower', []),
]


def generate_launch_description():
    share = get_package_share_directory('rosmaster_obstacle_course')
    navigation_share = get_package_share_directory('yahboom_rosmaster_navigation')

    arguments = [
        DeclareLaunchArgument(
            'map', default_value=os.path.join(share, 'maps', 'obstacle_course.yaml'),
            description='Full path to the map .yaml, for example your own SLAM map'),
        DeclareLaunchArgument(
            'world', default_value=os.path.join(share, 'worlds', 'obstacle_course.world'),
            description='Full path to the Gazebo world'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml'),
            description='Full path to the Nav2 settings'),
        DeclareLaunchArgument(
            'headless', default_value='False', choices=['True', 'False'],
            description='True runs Gazebo without its window'),
        DeclareLaunchArgument(
            'use_rviz', default_value='true', choices=['true', 'false'],
            description='Open RViz'),
    ]
    sim_time = {'use_sim_time': True}

    gazebo_launch = os.path.join(get_package_share_directory('yahboom_rosmaster_gazebo'),
                                 'launch', 'yahboom_rosmaster.gazebo.launch.py')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch), launch_arguments={
        # An absolute path overrides the package's own worlds folder.
        'world_file': LaunchConfiguration('world'),
        'headless': LaunchConfiguration('headless'),
        'use_rviz': 'false',
        # Use the wheel odometry directly. The upstream EKF under-reports sideways
        # motion (0.48 m for a 0.76 m strafe), which is enough to clip a pole, and
        # its position estimate can blow up to absurd values.
        'enable_odom_tf': 'true',
    }.items())

    nav2 = [
        Node(package=package, executable=name, name=name, output='screen',
             parameters=[LaunchConfiguration('params_file')]
             + ([{'yaml_filename': LaunchConfiguration('map')}] if name == 'map_server' else []),
             remappings=remappings)
        for package, name, remappings in NAV2_NODES
    ]
    nav2.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[sim_time, {
            'autostart': True,
            'bond_timeout': 10.0,
            'node_names': [name for _, name, _ in NAV2_NODES]}]))

    wait_for_robot = Node(package='rosmaster_obstacle_course', executable='wait_for_robot.py',
                          output='screen')

    def start_nav2(event, _context):
        if event.returncode == 0:
            return nav2
        return [LogInfo(msg='The robot never became ready, so Nav2 was not started.'),
                EmitEvent(event=Shutdown(reason='robot not ready'))]

    rviz = Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(navigation_share, 'rviz', 'nav2_default_view.rviz')],
                parameters=[sim_time], condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription(arguments + [
        # RViz must come before Gazebo: the use_rviz=false passed to the Gazebo
        # launch file also overwrites this file's own use_rviz from then on.
        rviz, gazebo, wait_for_robot,
        RegisterEventHandler(OnProcessExit(target_action=wait_for_robot, on_exit=start_nav2)),
    ])
