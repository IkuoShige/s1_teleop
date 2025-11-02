#!/usr/bin/env python3
"""
Launch file for RoboMaster S1 keyboard teleoperation.
Simple keyboard control for debugging and testing.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Launch arguments
    max_linear_vel_arg = DeclareLaunchArgument(
        'max_linear_velocity',
        default_value='1.0',
        description='Maximum linear velocity [m/s]'
    )
    
    max_angular_vel_arg = DeclareLaunchArgument(
        'max_angular_velocity',
        default_value='2.0',
        description='Maximum angular velocity [rad/s]'
    )
    
    linear_step_arg = DeclareLaunchArgument(
        'linear_step',
        default_value='0.1',
        description='Linear velocity step [m/s]'
    )
    
    angular_step_arg = DeclareLaunchArgument(
        'angular_step',
        default_value='0.1',
        description='Angular velocity step [rad/s]'
    )
    
    # S1 Keyboard teleoperation node
    s1_keyboard_teleop_node = Node(
        package='s1_teleop',
        executable='s1_keyboard_teleop',
        name='s1_keyboard_teleop',
        parameters=[{
            'max_linear_velocity': LaunchConfiguration('max_linear_velocity'),
            'max_angular_velocity': LaunchConfiguration('max_angular_velocity'),
            'linear_step': LaunchConfiguration('linear_step'),
            'angular_step': LaunchConfiguration('angular_step'),
        }],
        remappings=[
            ('cmd_vel', 'cmd_vel'),
        ],
        output='screen'
    )
    
    return LaunchDescription([
        max_linear_vel_arg,
        max_angular_vel_arg,
        linear_step_arg,
        angular_step_arg,
        s1_keyboard_teleop_node,
    ])
