#!/usr/bin/env python3
from launch_ros.parameter_descriptions import ParameterValue

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
import os


def generate_launch_description():

    # ==========================================================
    # Robot description
    # ==========================================================

    description_package = get_package_share_directory(
        'robot_description'
    )

    urdf_file = os.path.join(
        description_package,
        'urdf',
        'robot.urdf.xacro'
    )

    # ==========================================================
    # Robot State Publisher
    # ==========================================================

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': ParameterValue(
                    Command(['xacro ', urdf_file]), value_type=str
                )
            }
        ]
    )


    # ==========================================================
    # Motor Driver
    # ==========================================================

    motor_driver = Node(
        package='motor_driver_pkg',
        executable='motor_sub',
        name='motor_driver_pkg',
        output='screen'
    )

    # ==========================================================
    # YDLIDAR
    # ==========================================================

    lidar = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[
            os.path.join(
                description_package,
                'config',
                'ydlidar.yaml'
            )
        ]
    )

    # ==========================================================
    # RF2O Laser Odometry
    # ==========================================================

    rf2o = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        parameters=[
            {
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom_rf2o',
                'publish_tf': True,
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
                'laser_frame_id': 'laser_frame',
            }
        ]
    )

    # ==========================================================
    # SLAM Toolbox
    # ==========================================================

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            )
        )
    )

    # ==========================================================
    # Return launch description
    # ==========================================================

    return LaunchDescription([
        robot_state_publisher,
        motor_driver,
        lidar,
        rf2o,
        slam,
    ])
