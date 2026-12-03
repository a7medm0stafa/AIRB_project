"""
Gazebo Harmonic + course house + TurtleBot3 Waffle Pi with OpenMANIPULATOR-X.

Starts Gazebo, robot_state_publisher, the robot spawner, the ROS <-> Gazebo bridge,
the arm/gripper controllers and the wheel-odometry and IMU nodes.

  ros2 launch airb_simulation simulation.launch.py
  ros2 launch airb_simulation simulation.launch.py gui:=false publish_odom_tf:=false
"""
import os
from pathlib import Path

from airb_simulation.robot_description import robot_description
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

SHARE = Path(get_package_share_directory('airb_simulation'))


def robot_nodes(context):
    publish_tf = LaunchConfiguration('publish_odom_tf').perform(context).lower() == 'true'
    spawn_pose = ['-x', LaunchConfiguration('x_pose'), '-y', LaunchConfiguration('y_pose'),
                  '-z', '0.01', '-Y', LaunchConfiguration('yaw')]
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description(),
                          'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'turtlebot3_manipulation', '-topic', 'robot_description']
             + spawn_pose),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': str(SHARE / 'config' / 'bridge.yaml'),
                          'use_sim_time': True}]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                        '--controller-manager-timeout', '120']),
        Node(package='airb_simulation', executable='noisy_odometry', output='screen',
             parameters=[{'use_sim_time': True, 'publish_tf': publish_tf}]),
        Node(package='airb_simulation', executable='noisy_imu', output='screen',
             parameters=[{'use_sim_time': True}]),
    ]


def generate_launch_description():
    gz_sim = Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py'
    gui = LaunchConfiguration('gui')
    headless = "'-r -s --headless-rendering '"
    gz_args = [PythonExpression(["'-r ' if '", gui, "' == 'true' else ", headless]),
               LaunchConfiguration('world')]
    model_path = str(SHARE / 'models') + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('world', default_value=str(SHARE / 'worlds' / 'house.sdf')),
        # If you change the spawn pose, also change amcl.initial_pose in config/nav2.yaml.
        DeclareLaunchArgument('x_pose', default_value='-2.65', description='Spawn x [m]'),
        DeclareLaunchArgument('y_pose', default_value='1.0', description='Spawn y [m]'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw [rad]'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true',
                              description='noisy_odometry broadcasts odom->base_footprint; '
                                          'set false when your filter publishes it'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', model_path),
        # Closing the Gazebo window stops everything, so no stale nodes keep publishing TF.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz_sim)),
                                 launch_arguments={'gz_args': gz_args,
                                                   'on_exit_shutdown': 'true'}.items()),
        OpaqueFunction(function=robot_nodes),
    ])
