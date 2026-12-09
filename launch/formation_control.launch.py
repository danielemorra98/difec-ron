from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    uav = LaunchConfiguration('uav_name')
    return LaunchDescription([
        DeclareLaunchArgument('uav_name', default_value='uav1'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_control', default_value='false'),
        DeclareLaunchArgument('compensate_detection_motion', default_value='true'),
        DeclareLaunchArgument('planar', default_value='false'),
        DeclareLaunchArgument('use_noise', default_value='true'),
        DeclareLaunchArgument('detections_topic', default_value='uvdar/filteredPoses'),
        DeclareLaunchArgument('velocity_topic', default_value='control_manager/velocity_reference'),
        DeclareLaunchArgument('formation_file', default_value=PathJoinSubstitution([
            FindPackageShare('difec_ron'), 'config', 'formation.csv',
        ])),
        Node(
            package='difec_ron',
            executable='formation_control',
            namespace=uav,
            output='screen',
            parameters=[{
                'uav_name': uav,
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'compensate_detection_motion': ParameterValue(
                    LaunchConfiguration('compensate_detection_motion'), value_type=bool),
                'control.planar': ParameterValue(LaunchConfiguration('planar'), value_type=bool),
                'control.enabled': ParameterValue(LaunchConfiguration('enable_control'), value_type=bool),
                'control.use_noise': ParameterValue(LaunchConfiguration('use_noise'), value_type=bool),
                'formation.filename': LaunchConfiguration('formation_file'),
            }],
            remappings=[
                ('~/detections_in', LaunchConfiguration('detections_topic')),
                ('~/velocity_out', LaunchConfiguration('velocity_topic')),
            ],
        ),
    ])
