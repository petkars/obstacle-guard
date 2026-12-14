"""Interactive version of one scenario, for looking at it in the Gazebo GUI.

  ros2 launch obstacle_guard_sim sim_scenario.launch.py \
      scenario:=$(ros2 pkg prefix obstacle_guard_sim)/share/obstacle_guard_sim/scenarios/accepted/sim01_box_in_field.yaml
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from obstacle_guard_sim import scenario as sc_lib


def _setup(context):
    share = get_package_share_directory('obstacle_guard_sim')
    sc = sc_lib.load(LaunchConfiguration('scenario').perform(context))
    world = os.path.join(tempfile.mkdtemp(), 'world.sdf')
    with open(world, 'w') as f:
        f.write(sc_lib.world_sdf(sc, os.path.join(share, 'worlds', 'guard_world.sdf.template')))
    return [
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             remappings=[('/lidar/points', '/lidar/points_raw')]),
        Node(package='obstacle_guard', executable='degradation_injector_node',
             parameters=[sc.get('degradation') or {}]),
        Node(package='obstacle_guard', executable='obstacle_guard_node', output='screen',
             parameters=[{'use_sim_time': True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario'),
        OpaqueFunction(function=_setup),
    ])
