"""
Everything for the robot: simulation + Nav2 + RViz (+ optional evaluation against ground truth).

Usage:
  ros2 launch airb_simulation bringup.launch.py
  ros2 launch airb_simulation bringup.launch.py gui:=false rviz:=false      # headless
  ros2 launch airb_simulation bringup.launch.py publish_odom_tf:=false      # your filter owns TF
  ros2 launch airb_simulation bringup.launch.py evaluate:=true results_dir:=~/ms3_results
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
    # The included files inherit the command-line arguments (gui, rviz, publish_odom_tf, ...).
    return LaunchDescription([
        DeclareLaunchArgument('evaluate', default_value='false',
                              description='Compare /odom and /odometry/filtered with truth'),
        DeclareLaunchArgument('results_dir', default_value='',
                              description='If set, write the evaluation CSV files here'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / 'simulation.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / 'navigation.launch.py'))),
        Node(package='airb_simulation', executable='localization_error', output='screen',
             parameters=[{'use_sim_time': True,
                          'estimate_topics': ['/odom', '/odometry/filtered'],
                          'output_dir': LaunchConfiguration('results_dir')}],
             condition=IfCondition(LaunchConfiguration('evaluate'))),
    ])
