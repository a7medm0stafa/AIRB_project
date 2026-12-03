"""
IMU of the AIRB robot: the Gazebo IMU plus the constant bias of a real MEMS chip.

Gazebo adds Gaussian white noise to the IMU (see robot_description.py) but does not apply a
bias. This node reads the simulated IMU (/sim/imu), adds a bias that is drawn once per run and
then stays constant, and publishes the result on /imu with the nominal noise covariances:

  gyro_meas  = gyro_gazebo  + b_g,   b_g = +/- N(GYRO_BIAS_MEAN, GYRO_BIAS_STDDEV^2)   (per axis)
  accel_meas = accel_gazebo + b_a,   b_a = +/- N(ACCEL_BIAS_MEAN, ACCEL_BIAS_STDDEV^2)

The errors are part of the robot and are fixed on purpose. The random seed changes every run.
"""
from airb_simulation.robot_description import IMU_NOISE
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

GYRO_BIAS_MEAN, GYRO_BIAS_STDDEV = 0.004, 0.001     # [rad/s]
ACCEL_BIAS_MEAN, ACCEL_BIAS_STDDEV = 0.02, 0.01     # [m/s^2]


def draw_bias(rng, mean, stddev):
    """Bias of the three axes: magnitude around `mean`, random sign."""
    return rng.choice([-1.0, 1.0], 3) * rng.normal(mean, stddev, 3)


class NoisyImu(Node):

    def __init__(self):
        super().__init__('noisy_imu')
        rng = np.random.default_rng()
        self.gyro_bias = draw_bias(rng, GYRO_BIAS_MEAN, GYRO_BIAS_STDDEV)
        self.accel_bias = draw_bias(rng, ACCEL_BIAS_MEAN, ACCEL_BIAS_STDDEV)
        gyro_var = IMU_NOISE['angular_velocity'][0] ** 2
        accel_var = IMU_NOISE['linear_acceleration'][0] ** 2
        self.gyro_cov = [gyro_var, 0.0, 0.0, 0.0, gyro_var, 0.0, 0.0, 0.0, gyro_var]
        self.accel_cov = [accel_var, 0.0, 0.0, 0.0, accel_var, 0.0, 0.0, 0.0, accel_var]
        self.publisher = self.create_publisher(Imu, '/imu', 50)
        self.create_subscription(Imu, '/sim/imu', self.on_imu, 50)
        self.get_logger().info('IMU on /imu')

    def on_imu(self, msg):
        msg.angular_velocity.x += self.gyro_bias[0]
        msg.angular_velocity.y += self.gyro_bias[1]
        msg.angular_velocity.z += self.gyro_bias[2]
        msg.linear_acceleration.x += self.accel_bias[0]
        msg.linear_acceleration.y += self.accel_bias[1]
        msg.linear_acceleration.z += self.accel_bias[2]
        msg.angular_velocity_covariance = self.gyro_cov
        msg.linear_acceleration_covariance = self.accel_cov
        msg.orientation_covariance[0] = -1.0  # no orientation (REP 145)
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NoisyImu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
