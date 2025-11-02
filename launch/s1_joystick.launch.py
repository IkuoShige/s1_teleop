#!/usr/bin/env python3
"""
Launch file for RoboMaster S1 joystick teleoperation.
Starts joy node and joystick teleop node with configuration.
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package directories
    s1_teleop_share = FindPackageShare('s1_teleop')
    
    # Configuration files
    joystick_config = PathJoinSubstitution([
        s1_teleop_share,
        'config',
        'joystick_config.yaml'
    ])
    
    # Launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=joystick_config,
        description='Path to joystick configuration file'
    )
    
    joystick_device_arg = DeclareLaunchArgument(
        'joystick_device',
        default_value='0',
        description='Joystick device ID (0, 1, 2, etc.)'
    )

    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level for teleop node'
    )

    # Joy node
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy',
        parameters=[
            LaunchConfiguration('config_file'),
            {'device_id': LaunchConfiguration('joystick_device')}
        ],
        remappings=[
            ('joy', 'joy'),
        ]
    )
    
    # S1 Joystick teleoperation node
    s1_joystick_teleop_node = Node(
        package='s1_teleop',
        executable='s1_joystick_teleop',
        name='s1_joystick_teleop',
        parameters=[LaunchConfiguration('config_file')],
        remappings=[
            ('joy', 'joy'),
            ('cmd_vel', 'cmd_vel'),
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')]
    )
    
    return LaunchDescription([
        config_file_arg,
        joystick_device_arg,
        log_level_arg,
        joy_node,
        s1_joystick_teleop_node,
    ])
