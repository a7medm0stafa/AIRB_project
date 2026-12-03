"""
Measure how far the robot's beliefs are from the simulator's ground truth.

For every topic in `estimate_topics` (nav_msgs/Odometry, odom frame) the estimated pose is
compared with /ground_truth/odom, both expressed relative to their first pose (the odom frame
starts where the robot starts). The full chain TF map -> base_footprint (AMCL + odometry or your
filter) is compared with ground truth in the map frame.

Every `report_period` seconds the current error, RMSE and maximum are logged. The errors are
also published on /evaluation/<topic>/error and /evaluation/map_tf/error (std_msgs/Float64).
If `output_dir` is set, one CSV per estimate that publishes (and map_tf.csv) is written there
at 10 Hz:
  time, true_x, true_y, true_yaw, est_x, est_y, est_yaw, position_error, yaw_error

Usage:
  ros2 run airb_simulation localization_error --ros-args -p use_sim_time:=true \
      -p estimate_topics:="['/odom', '/odometry/filtered']" -p output_dir:=$HOME/ms3_results
"""
import csv
import math
from pathlib import Path

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

CSV_PERIOD = 0.1  # [s] simulation time between CSV rows


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(origin, pose):
    """Express planar pose (x, y, yaw) in the frame of planar pose `origin`."""
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - origin[2]))


class Track:
    """Error statistics (and optional CSV log) of one estimate."""

    def __init__(self, name, output_dir):
        self.name = name
        self.count, self.square_sum, self.maximum, self.last = 0, 0.0, 0.0, 0.0
        self.last_row = -math.inf
        self.path = Path(output_dir).expanduser() / f'{name}.csv' if output_dir else None
        self.writer = None

    def open_csv(self):
        """Create the CSV file (on the first sample, so silent topics leave no empty file)."""
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open('w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['time', 'true_x', 'true_y', 'true_yaw', 'est_x', 'est_y',
                              'est_yaw', 'position_error', 'yaw_error'])

    def add(self, time, truth, estimate):
        error = math.hypot(truth[0] - estimate[0], truth[1] - estimate[1])
        yaw_error = wrap(estimate[2] - truth[2])
        self.count += 1
        self.square_sum += error * error
        self.maximum = max(self.maximum, error)
        self.last = error
        if self.path is not None and time - self.last_row >= CSV_PERIOD:
            if self.writer is None:
                self.open_csv()
            self.last_row = time
            values = [*truth, *estimate, error, yaw_error]
            self.writer.writerow([f'{time:.3f}'] + [f'{v:.4f}' for v in values])
            self.file.flush()
        return error

    def summary(self):
        if not self.count:
            return f'{self.name}: no data'
        rmse = math.sqrt(self.square_sum / self.count)
        return f'{self.name}: now {self.last:.3f} m, RMSE {rmse:.3f} m, max {self.maximum:.3f} m'


class LocalizationError(Node):

    def __init__(self):
        super().__init__('localization_error')
        topics = self.declare_parameter('estimate_topics', ['/odom']).value
        output_dir = self.declare_parameter('output_dir', '').value
        period = self.declare_parameter('report_period', 5.0).value
        self.truth = None
        self.truth_origin = None
        self.tracks = {}
        for topic in topics:
            name = topic.strip('/').replace('/', '_')
            track = Track(name, output_dir)
            track.origin = None
            track.publisher = self.create_publisher(Float64, f'/evaluation/{name}/error', 10)
            self.tracks[topic] = track
            self.create_subscription(Odometry, topic,
                                     lambda msg, t=track: self.on_estimate(t, msg), 20)
        self.map_track = Track('map_tf', output_dir)
        self.map_publisher = self.create_publisher(Float64, '/evaluation/map_tf/error', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_truth, 20)
        self.create_timer(0.1, self.check_map)
        self.create_timer(period, self.report)
        where = f', writing CSV to {output_dir}' if output_dir else ''
        self.get_logger().info(f'Comparing {", ".join(topics)} and TF map->base_footprint '
                               f'with /ground_truth/odom{where}')

    @staticmethod
    def planar(pose):
        return (pose.position.x, pose.position.y, yaw_of(pose.orientation))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        self.truth = self.planar(msg.pose.pose)

    def on_estimate(self, track, msg):
        if self.truth is None:
            return
        estimate = self.planar(msg.pose.pose)
        if track.origin is None:
            track.origin = (self.truth, estimate)
            return
        error = track.add(self.now(), relative(track.origin[0], self.truth),
                          relative(track.origin[1], estimate))
        track.publisher.publish(Float64(data=error))

    def check_map(self):
        if self.truth is None:
            return
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return
        q = t.transform.rotation
        estimate = (t.transform.translation.x, t.transform.translation.y, yaw_of(q))
        error = self.map_track.add(self.now(), self.truth, estimate)
        self.map_publisher.publish(Float64(data=error))

    def report(self):
        lines = [track.summary() for track in self.tracks.values()] + [self.map_track.summary()]
        self.get_logger().info(' | '.join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationError()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
