"""Headless three-UAV DIFEC scenario for ROS 2 Jazzy."""

import csv
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def include(package, filename, **arguments):
    return GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare(package), 'launch', filename])),
            launch_arguments=arguments.items(),
        ),
    ])


def generate_launch_description():
    simulator = 'mrs_multirotor_simulator'
    share = FindPackageShare('difec_ron')
    formation = Path(get_package_share_directory('difec_ron')) / 'config' / 'formation.csv'
    with formation.open(newline='') as stream:
        agents = {
            row['uav_name'].strip(): int(row['uvdar_id'])
            for row in csv.DictReader(stream, skipinitialspace=True)
        }

    def config(filename):
        return PathJoinSubstitution([share, 'config', 'mrs_simulation', filename])

    actions = [
        SetEnvironmentVariable('RUN_TYPE', 'simulation'),
        DeclareLaunchArgument('enable_control', default_value='false'),
        DeclareLaunchArgument('use_noise', default_value='true'),
        DeclareLaunchArgument('noise_model', default_value='uvdar', choices=['uvdar', 'paper_gaussian']),
        DeclareLaunchArgument('noise_scale', default_value='1.0'),
        DeclareLaunchArgument('dropout_probability', default_value='0.02'),
        DeclareLaunchArgument('marker_dropout_probability', default_value='0.05'),
        DeclareLaunchArgument('seed', default_value='42'),
        include(simulator, 'multirotor_simulator.launch.py', custom_config=config('simulator.yaml')),
        Node(
            package='uvdar_relative_pose_simulator',
            executable='noisy_relative_pose.py',
            output='screen',
            parameters=[PathJoinSubstitution([
                FindPackageShare('uvdar_relative_pose_simulator'), 'config', 'paper_gaussian.yaml',
            ]), {
                'use_sim_time': True,
                'agent_names': list(agents),
                'agent_ids': list(agents.values()),
                'marker_dropout_probability': ParameterValue(
                    LaunchConfiguration('marker_dropout_probability'), value_type=float),
                'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
                'noise_model': ParameterValue(LaunchConfiguration('noise_model'), value_type=str),
                'noise_scale': ParameterValue(LaunchConfiguration('noise_scale'), value_type=float),
                'dropout_probability': ParameterValue(
                    LaunchConfiguration('dropout_probability'), value_type=float),
            }],
        ),
    ]
    platform = PathJoinSubstitution([
        FindPackageShare(simulator), 'config', 'mrs_uav_system', 'x500.yaml',
    ])
    for uav in ('uav1', 'uav2', 'uav3'):
        actions.extend([
            include(simulator, 'hw_api.launch.py',
                    uav_name=uav, use_sim_time='true', custom_config=config('hw_api.yaml')),
            include('mrs_uav_core', 'core.launch.py',
                    uav_name=uav, use_sim_time='true', platform_config=platform,
                    world_config=config('world_config.yaml'), custom_config=config('custom_config.yaml'),
                    network_config=config('network_config.yaml')),
            include('mrs_uav_autostart', 'automatic_start.launch.py',
                    uav_name=uav, use_sim_time='true', custom_config=config('custom_config.yaml')),
            include('difec_ron', 'formation_control.launch.py',
                    uav_name=uav, use_sim_time='true', formation_file=str(formation),
                    compensate_detection_motion='false', planar='true',
                    enable_control=LaunchConfiguration('enable_control'),
                    use_noise=LaunchConfiguration('use_noise')),
        ])
    return LaunchDescription(actions)
