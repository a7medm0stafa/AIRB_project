"""
Wheel odometry of the AIRB robot, with the errors of real wheel encoders.

Gazebo's differential-drive system computes perfect odometry. A real robot's encoders do not:
the wheel radius and separation are never exactly known, readings are noisy, and wheels slip.
This node takes the robot's true body-frame velocity (/ground_truth/odom), applies those errors
and dead-reckons the result into /odom (frame odom -> base_footprint), so the pose DRIFTS.

Error model, applied while the robot moves (encoders read exactly zero at rest):
  v_meas = v_true * (1 + LINEAR_SCALE_ERROR) * slip + N(0, LINEAR_STDDEV^2)
  w_meas = w_true * (1 + ANGULAR_SCALE_ERROR) + b + N(0, ANGULAR_STDDEV^2)
  b     <- b + N(0, ANGULAR_BIAS_WALK^2 * dt)
  slip   = SLIP_FACTOR during a slip event (probability SLIP_PROBABILITY per message), else 1

The errors are part of the robot and are fixed on purpose. The random seed changes every run.

Parameter publish_tf (default true): also broadcast odom -> base_footprint, so Nav2 works
without a filter. Set it to false (launch argument publish_odom_tf:=false) when your own
filter publishes that transform.
"""
import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

# Encoder error model of the robot.
ROBOT_ODOMETRY_ERRORS = {
    'linear_scale_error': 0.03,    # measured v is 3 % too large (wheel radius error)
    'angular_scale_error': -0.04,  # measured w is 4 % too small (wheel separation error)
    'linear_stddev': 0.02,         # [m/s]
    'angular_stddev': 0.03,        # [rad/s]
    'angular_bias_walk': 0.0005,   # [rad/s/sqrt(s)]
    'slip_probability': 0.01,      # per 50 Hz message while moving
    'slip_factor': 0.3,
    'slip_duration': 0.3,          # [s]
}
NO_ERRORS = {'linear_scale_error': 0.0, 'angular_scale_error': 0.0, 'linear_stddev': 0.0,
             'angular_stddev': 0.0, 'angular_bias_walk': 0.0, 'slip_probability': 0.0,
             'slip_factor': 1.0, 'slip_duration': 0.0}
STANDSTILL = 1e-3  # [m/s] or [rad/s]: below this the robot is treated as stationary


class OdometryNoiseModel:
    """Dead reckoning with corrupted velocities (pure Python, unit tested)."""

    def __init__(self, seed=None, **errors):
        self.rng = np.random.default_rng(seed)
        self.p = dict(NO_ERRORS)
        self.p.update(errors)
        self.x = self.y = self.yaw = 0.0
        self.bias = 0.0
        self.slip_left = 0.0

    def measure(self, v_true, w_true, dt):
        """Return the measured (v, w) for one time step and integrate the pose."""
        p = self.p
        if abs(v_true) < STANDSTILL and abs(w_true) < STANDSTILL:
            return 0.0, 0.0
        if dt > 0.0 and p['angular_bias_walk'] > 0:
            self.bias += self.rng.normal(0.0, p['angular_bias_walk'] * math.sqrt(dt))
        slip_starts = p['slip_probability'] > 0 and self.rng.random() < p['slip_probability']
        if self.slip_left <= 0.0 and slip_starts:
            self.slip_left = p['slip_duration']
        slip = p['slip_factor'] if self.slip_left > 0.0 else 1.0
        self.slip_left -= dt

        v = v_true * (1.0 + p['linear_scale_error']) * slip
        w = w_true * (1.0 + p['angular_scale_error']) + self.bias
        if p['linear_stddev'] > 0:
            v += self.rng.normal(0.0, p['linear_stddev'])
        if p['angular_stddev'] > 0:
            w += self.rng.normal(0.0, p['angular_stddev'])

        # Midpoint integration of the unicycle model.
        mid = self.yaw + 0.5 * w * dt
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        return v, w


class NoisyOdometry(Node):

    def __init__(self):
        super().__init__('noisy_odometry')
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.model = OdometryNoiseModel(None, **ROBOT_ODOMETRY_ERRORS)
        self.last_stamp = None
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
        self.broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 20)
        self.get_logger().info(f'Wheel odometry on /odom (publish_tf={self.publish_tf})')

    def on_truth(self, truth):
        stamp = truth.header.stamp.sec + truth.header.stamp.nanosec * 1e-9
        if self.last_stamp is None or stamp <= self.last_stamp:
            if self.last_stamp is not None:  # simulation was reset: restart integration
                self.model.x = self.model.y = self.model.yaw = 0.0
            self.last_stamp = stamp
            return
        dt = stamp - self.last_stamp
        self.last_stamp = stamp
        v, w = self.model.measure(truth.twist.twist.linear.x, truth.twist.twist.angular.z, dt)

        odom = Odometry()
        odom.header.stamp = truth.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.model.x
        odom.pose.pose.position.y = self.model.y
        odom.pose.pose.orientation.z = math.sin(self.model.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.model.yaw / 2.0)
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        # Nominal encoder noise variances (row-major 6x6: x y z roll pitch yaw), like a datasheet.
        odom.twist.covariance[0] = ROBOT_ODOMETRY_ERRORS['linear_stddev'] ** 2
        odom.twist.covariance[35] = ROBOT_ODOMETRY_ERRORS['angular_stddev'] ** 2
        self.publisher.publish(odom)

        if self.broadcaster is not None:
            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = 'base_footprint'
            transform.transform.translation.x = self.model.x
            transform.transform.translation.y = self.model.y
            transform.transform.rotation = odom.pose.pose.orientation
            self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = NoisyOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
