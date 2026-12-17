# Copyright 2026. Course project: adaptive DWA for Nav2.
"""Start the Nav2 stack with the adaptive DWA controller.

The stack is intentionally minimal: map_server + AMCL (optional) + planner,
controller, behaviour and BT navigator servers. No stock Nav2 node is modified,
the local controller is loaded through pluginlib.

Every node reads the *filtered* simulation clock (/clock_filtered) instead of
the raw Gazebo clock, see scripts/clock_filter.py for the rationale.
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CLOCK_REMAP = [('/clock', '/clock_filtered')]

# Helper scripts are launched through the interpreter (see simulation.launch.py).
SCRIPT_DIR = os.path.join(
    get_package_prefix('adaptive_dwa_bringup'), 'lib', 'adaptive_dwa_bringup')


def _initial_pose_node(context):
    values = [
        float(LaunchConfiguration('initial_x').perform(context)),
        float(LaunchConfiguration('initial_y').perform(context)),
        float(LaunchConfiguration('initial_yaw').perform(context)),
    ]
    command = [
        'python3', os.path.join(SCRIPT_DIR, 'initial_pose_publisher.py'), '--ros-args',
        '-r', '__node:=initial_pose_publisher',
        '-p', f'x:={values[0]}', '-p', f'y:={values[1]}', '-p', f'yaw:={values[2]}',
        '-p', 'repetitions:=6', '-p', 'period:=1.0',
        '-p', f"use_sim_time:={LaunchConfiguration('use_sim_time').perform(context)}",
        '-r', '/clock:=/clock_filtered',
    ]
    return [ExecuteProcess(
        cmd=command, name='initial_pose_publisher', output='screen',
        condition=IfCondition(LaunchConfiguration('use_localization')))]


def generate_launch_description():
    bringup_dir = get_package_share_directory('adaptive_dwa_bringup')

    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool)
    autostart = ParameterValue(
        LaunchConfiguration('autostart'), value_type=bool)

    params_file = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map')
    use_localization = LaunchConfiguration('use_localization')

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params_file, {
            'yaml_filename': map_yaml,
            'use_sim_time': use_sim_time,
        }],
        remappings=CLOCK_REMAP,
        condition=IfCondition(use_localization),
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=CLOCK_REMAP,
        condition=IfCondition(use_localization),
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=CLOCK_REMAP,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=CLOCK_REMAP,
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=CLOCK_REMAP,
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=CLOCK_REMAP,
    )

    lifecycle_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'bond_timeout': 0.0,
            'node_names': ['map_server', 'amcl'],
        }],
        remappings=CLOCK_REMAP,
        condition=IfCondition(use_localization),
    )

    lifecycle_navigation = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'bond_timeout': 0.0,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
            ],
        }],
        remappings=CLOCK_REMAP,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo /clock'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically bring up the lifecycle nodes'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
            description='Full path to the Nav2 parameter file'),
        DeclareLaunchArgument(
            'map', default_value='', description='Full path to the map yaml'),
        DeclareLaunchArgument(
            'use_localization', default_value='true',
            description='Start map_server + AMCL (false when using SLAM)'),
        DeclareLaunchArgument(
            'initial_x', default_value='0.9', description='Coarse AMCL initial pose x'),
        DeclareLaunchArgument(
            'initial_y', default_value='0.9', description='Coarse AMCL initial pose y'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='0.0', description='Coarse AMCL initial yaw'),
        map_server,
        amcl,
        OpaqueFunction(function=_initial_pose_node),
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_localization,
        lifecycle_navigation,
    ])
