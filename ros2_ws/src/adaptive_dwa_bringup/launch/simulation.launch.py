# Copyright 2026. Course project: adaptive DWA for Nav2.
"""Full simulation: Gazebo Harmonic world + robot + Nav2 + adaptive DWA controller.

Examples
--------
  ros2 launch adaptive_dwa_bringup simulation.launch.py world:=open_hall
  ros2 launch adaptive_dwa_bringup simulation.launch.py world:=intersection rviz:=true
  ros2 launch adaptive_dwa_bringup simulation.launch.py world:=narrow_corridor headless:=true
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# All nodes use the monotonic filtered clock (see scripts/clock_filter.py).
CLOCK_REMAP = [('/clock', '/clock_filtered')]

# The helper nodes are plain Python scripts. They are started through the
# interpreter so that the launch works even if the source checkout lost the
# executable bit (a classic colcon --symlink-install pitfall).
SCRIPT_DIR = os.path.join(
    get_package_prefix('adaptive_dwa_bringup'), 'lib', 'adaptive_dwa_bringup')


def script_node(script, node_name, parameters=None, remappings=None, condition=None):
    # Parameters may be substitutions, so they are passed as lists of
    # substitutions and concatenated by launch (an f-string would stringify the
    # LaunchConfiguration object instead of resolving it).
    args = ['python3', os.path.join(SCRIPT_DIR, script), '--ros-args',
            '-r', '__node:=' + node_name]
    for key, value in (parameters or {}).items():
        if isinstance(value, (bool, int, float)):
            value = str(value)
        args += ['-p', [key + ':=', value]]
    for source, target in (remappings or []):
        args += ['-r', source + ':=' + target]
    return ExecuteProcess(cmd=args, name=node_name, output='screen', condition=condition)


def generate_launch_description():
    bringup_dir = get_package_share_directory('adaptive_dwa_bringup')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    urdf_path = os.path.join(bringup_dir, 'urdf', 'adaptive_dwa_bot.urdf.xacro')
    bridge_config = os.path.join(bringup_dir, 'config', 'gz_bridge.yaml')
    default_params = os.path.join(bringup_dir, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(bringup_dir, 'rviz', 'nav2_adaptive_dwa.rviz')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    dynamic_obstacle = LaunchConfiguration('dynamic_obstacle')

    world_path = PathJoinSubstitution([bringup_dir, 'worlds', [world, '.sdf']])
    map_path = PathJoinSubstitution([bringup_dir, 'maps', [world, '.yaml']])
    scenario_path = PathJoinSubstitution(
        [bringup_dir, 'config', 'scenarios', [world, '.json']])

    robot_description = ParameterValue(
        Command(['xacro ', urdf_path]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            # All joints but the wheels are fixed, so the static publisher is
            # enough; a periodic re-publish only desynchronises the TF stamps.
            'publish_frequency': 0.0,
        }],
        remappings=CLOCK_REMAP,
    )

    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -s --headless-rendering -v 3 ', world_path],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=IfCondition(headless),
    )

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 3 ', world_path],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=UnlessCondition(headless),
    )

    spawn_robot = TimerAction(
        period=3.0,
        actions=[Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_adaptive_dwa_bot',
            output='screen',
            arguments=[
                '-topic', 'robot_description',
                '-name', 'adaptive_dwa_bot',
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', '0.01',
                '-Y', LaunchConfiguration('yaw'),
            ],
            parameters=[{'use_sim_time': use_sim_time}],
            remappings=CLOCK_REMAP,
        )],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': use_sim_time,
        }],
    )

    # Monotonic simulation clock (see scripts/clock_filter.py).
    clock_filter = script_node(
        'clock_filter.py', 'clock_filter',
        {'input_topic': '/clock',
         'output_topic': '/clock_filtered',
         'publish_rate': 50.0})

    odom_tf = script_node(
        'odom_tf_broadcaster.py', 'odom_tf_broadcaster',
        {'use_sim_time': LaunchConfiguration('use_sim_time')},
        CLOCK_REMAP)

    moving_obstacle = script_node(
        'moving_obstacle.py', 'moving_obstacle',
        {'scenario_file': scenario_path,
         'use_sim_time': LaunchConfiguration('use_sim_time')},
        CLOCK_REMAP, condition=IfCondition(dynamic_obstacle))

    navigation = TimerAction(
        period=6.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'navigation.launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': LaunchConfiguration('autostart'),
                'params_file': LaunchConfiguration('params_file'),
                'map': map_path,
                'use_localization': LaunchConfiguration('use_localization'),
                'initial_x': LaunchConfiguration('x'),
                'initial_y': LaunchConfiguration('y'),
                'initial_yaw': LaunchConfiguration('yaw'),
            }.items(),
        )],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=CLOCK_REMAP,
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='open_hall',
            description='open_hall | narrow_corridor | intersection'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo /clock'),
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='Run the Gazebo server without the GUI'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Start RViz2 with the adaptive DWA layout'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Automatically bring up the Nav2 lifecycle nodes'),
        DeclareLaunchArgument(
            'x', default_value='0.9', description='Robot spawn x [m]'),
        DeclareLaunchArgument(
            'y', default_value='0.9', description='Robot spawn y [m]'),
        DeclareLaunchArgument(
            'yaw', default_value='0.6', description='Robot spawn yaw [rad]'),
        DeclareLaunchArgument(
            'dynamic_obstacle', default_value='true',
            description='Start the patrolling obstacle driver '
                        '(it stays idle when the scenario has no obstacle)'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Nav2 parameter file (use an ablation variant to disable adaptation)'),
        DeclareLaunchArgument(
            'use_localization', default_value='true',
            description='map_server + AMCL (false when SLAM Toolbox is used)'),
        robot_state_publisher,
        gz_sim_headless,
        gz_sim_gui,
        bridge,
        clock_filter,
        odom_tf,
        moving_obstacle,
        spawn_robot,
        navigation,
        rviz,
    ])
