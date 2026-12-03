"""
Optional: build your own map of the house with slam_toolbox while driving with teleop.

Usage:
  ros2 launch airb_simulation slam.launch.py
  ros2 run airb_control teleop                          # in another terminal
  ros2 run nav2_map_server map_saver_cli -f ~/my_house_map
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = Path(get_package_share_directory('airb_simulation')) / 'launch'
    slam = Path(get_package_share_directory('slam_toolbox'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / 'simulation.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / 'launch' / 'online_async_launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(slam / 'config' / 'slam_toolbox_default.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
