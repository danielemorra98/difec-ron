"""Open the live formation view alongside the MRS simulator."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    layout = PathJoinSubstitution([
        FindPackageShare('difec_ron'), 'rviz', 'formation.rviz',
    ])
    return LaunchDescription([
        Node(package='difec_ron', executable='rviz_formation_tf.py', output='screen'),
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', layout],
            parameters=[{'use_sim_time': True}], output='screen',
        ),
    ])
