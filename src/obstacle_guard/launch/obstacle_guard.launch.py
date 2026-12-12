import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('obstacle_guard'), 'config', 'params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='obstacle_guard',
            executable='obstacle_guard_node',
            name='obstacle_guard',
            parameters=[params, {'use_sim_time': use_sim_time}],
            output='screen',
        ),
    ])
