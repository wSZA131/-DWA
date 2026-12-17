# Copyright 2026. Course project: adaptive DWA for Nav2.
"""Simulation + SLAM Toolbox (online async mapping) + Nav2.

Used to build the maps from scratch instead of loading the generated occupancy
grids. The generated maps in ``maps/`` are produced from the same geometry, so
both routes describe the same environment.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_dir = get_package_share_directory('adaptive_dwa_bringup')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    slam_params = os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml')

    slam_toolbox = TimerAction(
        period=8.0,
        actions=[Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params, {'use_sim_time': use_sim_time}],
        )],
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'simulation.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'headless': LaunchConfiguration('headless'),
            'rviz': LaunchConfiguration('rviz'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'dynamic_obstacle': LaunchConfiguration('dynamic_obstacle'),
            'use_localization': 'false',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='open_hall'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('dynamic_obstacle', default_value='false'),
        slam_toolbox,
        simulation,
    ])
