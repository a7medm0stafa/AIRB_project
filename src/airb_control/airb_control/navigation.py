"""
Send navigation goals to Nav2 with the NavigateToPose action.

Two ways to use it:

1. One-shot command (blocks until the goal is reached or fails):
     ros2 run airb_control go_to 1.0 2.0            # x y   [m], map frame
     ros2 run airb_control go_to 1.0 2.0 90         # x y yaw[deg]
     ros2 run airb_control go_to livingroom         # a name from config/locations.yaml

2. Long-running node, driven by topics (for a higher-level controller such as a planner):
     ros2 run airb_control navigator
   inputs:  /navigator/goal_pose      geometry_msgs/PoseStamped (frame_id: map)
            /navigator/goal_location  std_msgs/String           (name from locations.yaml)
            /navigator/cancel         std_msgs/Empty
   output:  /navigator/status         std_msgs/String, one of
              "ACTIVE <goal>", "SUCCEEDED <goal>", "FAILED <goal>: <reason>", "CANCELED <goal>"
"""
import math
from pathlib import Path
import sys

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Empty, String
import yaml


def default_locations_file():
    return str(Path(get_package_share_directory('airb_control')) / 'config' / 'locations.yaml')


def load_locations(path):
    """Read {name: [x, y, yaw_deg]} from a YAML file."""
    data = yaml.safe_load(Path(path).read_text()) or {}
    locations = data.get('locations', {})
    return {str(name).lower(): [float(v) for v in values] for name, values in locations.items()}


def make_pose(x, y, yaw_deg=0.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'  # stamp left at 0 = "use the latest transform"
    pose.pose.position.x, pose.pose.position.y = float(x), float(y)
    yaw = math.radians(float(yaw_deg))
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    return pose


class NavigationClient:
    """
    Thin wrapper around the Nav2 NavigateToPose action client.

    `send(pose, done_callback)` is non-blocking; done_callback(success: bool, message: str)
    is called from the node's executor when Nav2 finishes.
    """

    def __init__(self, node, action_name='navigate_to_pose'):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, action_name)
        self.handle = None
        self.remaining = None  # last distance_remaining feedback [m]

    @property
    def busy(self):
        return self.handle is not None

    def send(self, pose, done_callback):
        if not self.client.wait_for_server(timeout_sec=5.0):
            done_callback(False, 'Nav2 is not running (navigate_to_pose action unavailable)')
            return
        goal = NavigateToPose.Goal(pose=pose)
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        future.add_done_callback(lambda f: self._accepted(f, done_callback))

    def cancel(self):
        if self.handle is not None:
            self.handle.cancel_goal_async()

    def _feedback(self, message):
        self.remaining = message.feedback.distance_remaining

    def _accepted(self, future, done_callback):
        handle = future.result()
        if not handle.accepted:
            done_callback(False, 'goal rejected by Nav2 (is the robot localized?)')
            return
        self.handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._finished(f, done_callback))

    def _finished(self, future, done_callback):
        self.handle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            done_callback(True, 'goal reached')
        elif status == GoalStatus.STATUS_CANCELED:
            done_callback(False, 'canceled')
        else:
            done_callback(False, f'Nav2 aborted the goal (status {status})')


class Navigator(Node):
    """Topic interface to Nav2, for teleop-free / planner-driven navigation."""

    def __init__(self):
        super().__init__('navigator')
        locations_file = self.declare_parameter('locations_file', default_locations_file()).value
        self.locations = load_locations(locations_file)
        self.navigation = NavigationClient(self)
        self.current = None
        self.status = self.create_publisher(String, '/navigator/status', 10)
        self.create_subscription(PoseStamped, '/navigator/goal_pose', self.on_pose, 10)
        self.create_subscription(String, '/navigator/goal_location', self.on_location, 10)
        self.create_subscription(Empty, '/navigator/cancel',
                                 lambda _: self.navigation.cancel(), 10)
        known = ', '.join(self.locations) or 'none'
        self.get_logger().info(f'Navigator ready. Known locations: {known}')

    def report(self, text):
        self.status.publish(String(data=text))
        self.get_logger().info(text)

    def on_location(self, msg):
        name = msg.data.strip().lower()
        if name not in self.locations:
            self.report(f'FAILED {name}: unknown location (known: {", ".join(self.locations)})')
            return
        self.start(name, make_pose(*self.locations[name]))

    def on_pose(self, pose):
        if pose.header.frame_id != 'map':
            self.report('FAILED pose: frame_id must be "map"')
            return
        self.start(f'({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})', pose)

    def start(self, name, pose):
        if self.navigation.busy:
            self.report(f'FAILED {name}: already navigating to {self.current}')
            return
        self.current = name
        self.report(f'ACTIVE {name}')
        self.navigation.send(pose, lambda ok, message: self.finished(name, ok, message))

    def finished(self, name, ok, message):
        if ok:
            self.report(f'SUCCEEDED {name}')
        elif message == 'canceled':
            self.report(f'CANCELED {name}')
        else:
            self.report(f'FAILED {name}: {message}')


def navigator_main(args=None):
    rclpy.init(args=args)
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def go_to_main(args=None):
    argv = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    rclpy.init(args=args)
    node = Node('go_to')
    locations_file = node.declare_parameter('locations_file', default_locations_file()).value
    locations = load_locations(locations_file)
    navigation = NavigationClient(node)
    try:
        if len(argv) == 1 and argv[0].lower() in locations:
            target = locations[argv[0].lower()]
        elif len(argv) in (2, 3):
            target = [float(v) for v in argv]
        else:
            print(__doc__.split('2.')[0])
            print('Known locations:', ', '.join(locations))
            return
        result = {}
        node.get_logger().info(f'Going to {argv} -> x={target[0]:.2f}, y={target[1]:.2f}')
        navigation.send(make_pose(*target),
                        lambda ok, message: result.update(ok=ok, message=message))
        last_report = node.get_clock().now()
        while rclpy.ok() and 'ok' not in result:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = node.get_clock().now()
            if navigation.remaining is not None and (now - last_report).nanoseconds > 2e9:
                node.get_logger().info(f'distance remaining: {navigation.remaining:.2f} m')
                last_report = now
        outcome = 'SUCCEEDED' if result.get('ok') else 'FAILED'
        node.get_logger().info(f'{outcome}: {result.get("message")}')
    except KeyboardInterrupt:
        navigation.cancel()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
