"""
Keyboard teleoperation for the TurtleBot3 base and the OpenMANIPULATOR-X arm.

Run it in its own terminal (it needs the keyboard):
  ros2 run airb_control teleop

The stock turtlebot3_teleop publishes TwistStamped on Jazzy, but the Gazebo bridge
and Nav2 in this package use geometry_msgs/Twist, so this node publishes Twist.
"""
import math
import select
import sys
import termios
import tty

from control_msgs.action import GripperCommand
from geometry_msgs.msg import Twist
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

HELP = """
AIRB teleop -- keep this terminal focused
---------------------------------------------------------------
 Base:     w / x : faster / slower forward      a / d : turn left / right
           s or space : stop
 Arm:      u / j : joint1 (base yaw)   + / -    i / k : joint2 (shoulder) + / -
           o / l : joint3 (elbow)      + / -    p / ; : joint4 (wrist)    + / -
           h : arm home pose
 Gripper:  g : open        c : close
 CTRL-C to quit
---------------------------------------------------------------"""

MAX_LINEAR, MAX_ANGULAR = 0.26, 1.82          # TurtleBot3 Waffle Pi limits
LINEAR_STEP, ANGULAR_STEP, JOINT_STEP = 0.02, 0.1, 0.05
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
LIMITS = [(-math.pi * 0.9, math.pi * 0.9), (-math.pi * 0.57, math.pi * 0.5),
          (-math.pi * 0.3, math.pi * 0.44), (-math.pi * 0.57, math.pi * 0.65)]
ARM_KEYS = {'u': (0, 1), 'j': (0, -1), 'i': (1, 1), 'k': (1, -1),
            'o': (2, 1), 'l': (2, -1), 'p': (3, 1), ';': (3, -1)}
HOME = [0.0, -1.0, 0.3, 0.7]
GRIPPER_OPEN, GRIPPER_CLOSED = 0.01, -0.01


def clamp(value, low, high):
    return min(max(value, low), high)


class Teleop(Node):
    def __init__(self):
        super().__init__('teleop')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(JointTrajectory,
                                             '/arm_controller/joint_trajectory', 10)
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        self.linear = self.angular = 0.0
        self.arm = None  # target arm joint positions, initialised from /joint_states

    def on_joint_states(self, msg):
        if self.arm is None and all(name in msg.name for name in JOINTS):
            self.arm = [msg.position[msg.name.index(name)] for name in JOINTS]

    def on_key(self, key):
        if key == 'w':
            self.linear = clamp(self.linear + LINEAR_STEP, -MAX_LINEAR, MAX_LINEAR)
        elif key == 'x':
            self.linear = clamp(self.linear - LINEAR_STEP, -MAX_LINEAR, MAX_LINEAR)
        elif key == 'a':
            self.angular = clamp(self.angular + ANGULAR_STEP, -MAX_ANGULAR, MAX_ANGULAR)
        elif key == 'd':
            self.angular = clamp(self.angular - ANGULAR_STEP, -MAX_ANGULAR, MAX_ANGULAR)
        elif key in ('s', ' '):
            self.linear = self.angular = 0.0
        elif key in ARM_KEYS or key == 'h':
            self.move_arm(key)
            return
        elif key in ('g', 'c'):
            self.move_gripper(GRIPPER_OPEN if key == 'g' else GRIPPER_CLOSED)
            return
        else:
            return
        twist = Twist()
        twist.linear.x, twist.angular.z = self.linear, self.angular
        self.cmd_pub.publish(twist)
        print(f'\rbase: linear {self.linear:+.2f} m/s, '
              f'angular {self.angular:+.2f} rad/s      ', end='')

    def move_arm(self, key):
        if self.arm is None:
            print('\rarm: waiting for /joint_states (are the controllers running?)', end='')
            return
        if key == 'h':
            self.arm = list(HOME)
        else:
            index, sign = ARM_KEYS[key]
            self.arm[index] = clamp(self.arm[index] + sign * JOINT_STEP, *LIMITS[index])
        trajectory = JointTrajectory(joint_names=JOINTS)
        point = JointTrajectoryPoint(positions=self.arm)
        point.time_from_start.nanosec = 300_000_000
        trajectory.points = [point]
        self.arm_pub.publish(trajectory)
        print('\rarm: ' + ', '.join(f'{v:+.2f}' for v in self.arm) + '      ', end='')

    def move_gripper(self, position):
        if not self.gripper.server_is_ready():
            print('\rgripper: action server not available      ', end='')
            return
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = 50.0
        self.gripper.send_goal_async(goal)
        print(f'\rgripper: {"open" if position > 0 else "close"}      ', end='')


def main(args=None):
    rclpy.init(args=args)
    node = Teleop()
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    try:
        tty.setraw(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready:
                key = sys.stdin.read(1)
                if key == '\x03':
                    break
                node.on_key(key)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print()
