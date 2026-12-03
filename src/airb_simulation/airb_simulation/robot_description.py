"""
Build the robot_description of the TurtleBot3 Waffle Pi + OpenMANIPULATOR-X for Gazebo Harmonic.

The `jazzy` branch of ROBOTIS-GIT/turtlebot3_manipulation still describes the robot with
Gazebo *Classic* plugins (libgazebo_ros_*.so). Instead of editing the upstream checkout, this
module expands its xacro and adapts the result for Gazebo Harmonic:

  * ros2_control hardware  -> gz_ros2_control/GazeboSimSystem (arm + gripper controllers)
  * wheels                 -> Gazebo DiffDrive system (listens on /cmd_vel)
  * 2D LiDAR               -> gpu_lidar on /scan, with Gaussian range noise
  * IMU                    -> /sim/imu, with gyro/accelerometer white noise, no orientation
                              (the noisy_imu node adds the bias and publishes /imu)
  * ground truth           -> Gazebo OdometryPublisher on /sim/ground_truth/odom

DiffDrive's own odometry is perfect, so it is sent to an unbridged topic; /odom is produced
by the noisy_odometry node instead.

The sensor noise below is part of the robot model. It is fixed on purpose: the Milestone 3
Kalman filter is evaluated against exactly this robot.
"""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro

WHEEL_SEPARATION = 0.287  # [m] TurtleBot3 Waffle Pi
WHEEL_RADIUS = 0.033      # [m]

# Sensor noise of the robot (Gazebo-native, Gaussian).
LIDAR_RANGE_STDDEV = 0.01      # [m] on every range reading
IMU_NOISE = {
    # group: (white-noise stddev,). Gazebo ignores <bias_mean>, so noisy_imu.py adds the bias.
    'angular_velocity': (0.005,),        # gyro  [rad/s]
    'linear_acceleration': (0.05,),      # accel [m/s^2]
}


def _add(parent, tag, text=None, **attributes):
    element = ET.SubElement(parent, tag, attributes)
    if text is not None:
        element.text = str(text)
    return element


def _gaussian(parent, stddev, bias_mean=0.0, bias_stddev=0.0):
    noise = _add(parent, 'noise', type='gaussian')
    _add(noise, 'mean', 0.0)
    _add(noise, 'stddev', float(stddev))
    _add(noise, 'bias_mean', float(bias_mean))
    _add(noise, 'bias_stddev', float(bias_stddev))


def _configure_lidar(sensor):
    sensor.set('type', 'gpu_lidar')
    sensor.find('ray').tag = 'lidar'
    settings = sensor.find('lidar')
    old_noise = settings.find('noise')
    if old_noise is not None:
        settings.remove(old_noise)
    _gaussian(settings, LIDAR_RANGE_STDDEV)
    _add(settings, 'visibility_mask', 1)  # do not see the robot's own arm (see visibility_flags)
    _add(sensor, 'topic', '/scan')
    _add(sensor, 'gz_frame_id', 'base_scan')


def _configure_imu(sensor):
    _add(sensor, 'topic', '/sim/imu')
    _add(sensor, 'gz_frame_id', 'imu_link')
    settings = sensor.find('imu')
    if settings is None:
        settings = _add(sensor, 'imu')
    for group, (stddev,) in IMU_NOISE.items():
        block = _add(settings, group)
        for axis in 'xyz':
            _gaussian(_add(block, axis), stddev)
    # Like a bare gyro/accelerometer chip: no absolute orientation is reported.
    _add(settings, 'enable_orientation', 'false')


def _plugin(parent, filename, name, settings):
    plugin = _add(parent, 'plugin', filename=filename, name=name)
    for key, value in settings.items():
        _add(plugin, key, value)
    return plugin


def robot_description():
    """Return the URDF (as a string) of the robot, ready to be spawned in Gazebo Harmonic."""
    share = Path(get_package_share_directory('airb_simulation'))
    upstream = Path(get_package_share_directory('turtlebot3_manipulation_description'))

    # The upstream xacro takes its ros2_control config from turtlebot3_manipulation_bringup;
    # point it at this package instead.
    source = (upstream / 'urdf' / 'turtlebot3_manipulation.urdf.xacro').read_text()
    source = source.replace('$(find turtlebot3_manipulation_bringup)', str(share))
    document = xacro.parse(source)
    xacro.process_doc(document, mappings={'use_sim': 'true'})
    root = ET.fromstring(document.toxml())

    # 1. Remove Gazebo Classic plugins and transmissions.
    for parent in root.iter():
        for plugin in list(parent.findall('plugin')):
            if 'libgazebo_ros' in plugin.get('filename', ''):
                parent.remove(plugin)
    for transmission in root.findall('transmission'):
        root.remove(transmission)

    # 2. ros2_control: Harmonic hardware plugin, arm + gripper only (wheels use DiffDrive).
    control = root.find('ros2_control')
    control.find('hardware/plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for sensor in control.findall('sensor'):
        control.remove(sensor)
    for joint in list(control.findall('joint')):
        if joint.get('name').startswith('wheel_'):
            control.remove(joint)
        elif joint.get('name') == 'gripper_right_joint':
            # The right finger mimics the left one: state only, no command interface.
            for element in list(joint):
                if element.tag in ('command_interface', 'param'):
                    joint.remove(element)

    # 3. Sensors.
    for sensor in root.findall('.//sensor'):
        if sensor.get('type') == 'ray':
            _configure_lidar(sensor)
        elif sensor.get('type') == 'imu':
            _configure_imu(sensor)
    for link in root.findall('link'):
        extension = _add(root, 'gazebo', reference=link.get('name'))
        _add(_add(extension, 'visual'), 'visibility_flags', 2)

    # 4. Gazebo systems.
    gazebo = _add(root, 'gazebo')
    control_plugin = _add(gazebo, 'plugin', filename='gz_ros2_control-system',
                          name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    _add(control_plugin, 'parameters', share / 'config' / 'controllers.yaml')
    _plugin(gazebo, 'gz-sim-diff-drive-system', 'gz::sim::systems::DiffDrive', {
        'left_joint': 'wheel_left_joint', 'right_joint': 'wheel_right_joint',
        'wheel_separation': WHEEL_SEPARATION, 'wheel_radius': WHEEL_RADIUS,
        'topic': '/cmd_vel',
        'odom_topic': '/sim/diff_drive/odom', 'tf_topic': '/sim/diff_drive/tf',  # not bridged
        'frame_id': 'odom', 'child_frame_id': 'base_footprint', 'odom_publish_frequency': 50})
    _plugin(gazebo, 'gz-sim-odometry-publisher-system', 'gz::sim::systems::OdometryPublisher', {
        'odom_frame': 'map', 'robot_base_frame': 'base_footprint',
        'odom_topic': '/sim/ground_truth/odom', 'tf_topic': '/sim/ground_truth/tf',
        'dimensions': 2, 'odom_publish_frequency': 50})

    # 5. Gazebo cannot resolve package:// URLs: use absolute file paths for meshes.
    for mesh in root.findall('.//mesh'):
        url = mesh.get('filename', '')
        if url.startswith('package://'):
            package, relative = url[len('package://'):].split('/', 1)
            mesh.set('filename', f'file://{get_package_share_directory(package)}/{relative}')
    return ET.tostring(root, encoding='unicode')
