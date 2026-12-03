"""
Nav2 (AMCL localization on the course map + navigation) and RViz.

Run it after simulation.launch.py, or use bringup.launch.py for both:
  ros2 launch airb_simulation navigation.launch.py [rviz:=false] [map:=...] [params_file:=...]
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
    share = Path(get_package_share_directory('airb_simulation'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    nav2_arguments = {'map': LaunchConfiguration('map'),
                      'params_file': LaunchConfiguration('params_file'),
                      'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False'}
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps' / 'map.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'nav2.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch' / 'bringup_launch.py')),
            launch_arguments=nav2_arguments.items()),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(nav2 / 'rviz' / 'nav2_default_view.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
