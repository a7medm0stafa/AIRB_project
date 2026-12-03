"""
OpenMANIPULATOR-X control node: arm poses and gripper open/close as ROS services.

Services (all std_srvs/srv/Trigger):
  /manipulator/open     open the gripper
  /manipulator/close    close the gripper
  /manipulator/home     move the arm to its stowed pose
  /manipulator/reach    move the arm forward and down (in front of the robot)
  /manipulator/pick     open -> reach -> close -> home
  /manipulator/place    reach -> open -> home

Usage:
  ros2 run airb_control manipulator
  ros2 service call /manipulator/pick std_srvs/srv/Trigger

Internally it uses the controllers started by airb_simulation:
  /arm_controller/follow_joint_trajectory  (control_msgs/action/FollowJointTrajectory)
  /gripper_controller/gripper_cmd          (control_msgs/action/GripperCommand)
"""
import threading

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']


class ManipulatorError(RuntimeError):
    pass


class Manipulator(Node):

    def __init__(self):
        super().__init__('manipulator')
        self.declare_parameter('home_pose', [0.0, -1.0, 0.3, 0.7])    # [rad] joint1..joint4
        self.declare_parameter('reach_pose', [0.0, 0.3, 0.5, 0.5])    # [rad] joint1..joint4
        self.declare_parameter('gripper_open', 0.01)                  # [m]
        self.declare_parameter('gripper_closed', -0.01)               # [m]
        self.declare_parameter('gripper_effort', 50.0)
        self.declare_parameter('motion_time', 2.0)                    # [s] per arm motion
        self.declare_parameter('timeout', 20.0)                       # [s] per action

        group = ReentrantCallbackGroup()
        self.busy = threading.Lock()
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory', callback_group=group)
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd',
                                    callback_group=group)
        sequences = {
            'open': [('gripper', 'gripper_open')],
            'close': [('gripper', 'gripper_closed')],
            'home': [('arm', 'home_pose')],
            'reach': [('arm', 'reach_pose')],
            'pick': [('gripper', 'gripper_open'), ('arm', 'reach_pose'),
                     ('gripper', 'gripper_closed'), ('arm', 'home_pose')],
            'place': [('arm', 'reach_pose'), ('gripper', 'gripper_open'), ('arm', 'home_pose')],
        }
        for name, steps in sequences.items():
            def callback(request, response, name=name, steps=steps):
                return self.serve(name, steps, response)
            self.create_service(Trigger, f'/manipulator/{name}', callback, callback_group=group)
        self.get_logger().info(
            'Manipulator ready: /manipulator/{open,close,home,reach,pick,place}')

    # ------------------------------------------------------------------ services
    def serve(self, name, steps, response):
        if not self.busy.acquire(blocking=False):
            response.success, response.message = False, 'manipulator is busy'
            return response
        try:
            for kind, parameter in steps:
                value = self.get_parameter(parameter).value
                if kind == 'arm':
                    self.move_arm(list(value))
                else:
                    self.move_gripper(float(value))
            response.success, response.message = True, f'{name} done'
            self.get_logger().info(response.message)
        except ManipulatorError as error:
            response.success, response.message = False, f'{name} failed: {error}'
            self.get_logger().error(response.message)
        finally:
            self.busy.release()
        return response

    # ------------------------------------------------------------------ motions
    def move_arm(self, positions):
        if len(positions) != len(ARM_JOINTS):
            raise ManipulatorError('an arm pose needs 4 joint angles')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint(positions=[float(p) for p in positions], velocities=[0.0] * 4)
        motion_time = float(self.get_parameter('motion_time').value)
        point.time_from_start = Duration(seconds=motion_time).to_msg()
        goal.trajectory.points = [point]
        result = self.execute(self.arm, goal)
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise ManipulatorError(
                f'arm controller error {result.error_code}: {result.error_string}')

    def move_gripper(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = float(self.get_parameter('gripper_effort').value)
        result = self.execute(self.gripper, goal)
        # When the fingers close on an object they stall before the target: that is a grasp.
        if not (result.reached_goal or result.stalled):
            raise ManipulatorError('gripper did not reach its target')

    def execute(self, client, goal):
        """Send an action goal and block (in this service thread) until its result arrives."""
        timeout = float(self.get_parameter('timeout').value)
        if not client.wait_for_server(timeout_sec=5.0):
            raise ManipulatorError(
                f'{client._action_name} is not available (are the controllers running?)')
        handle = self.wait(client.send_goal_async(goal), timeout)
        if not handle.accepted:
            raise ManipulatorError('goal rejected by the controller')
        try:
            result = self.wait(handle.get_result_async(), timeout)
        except ManipulatorError:
            handle.cancel_goal_async()
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise ManipulatorError(f'action finished with status {result.status}')
        return result.result

    @staticmethod
    def wait(future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise ManipulatorError('timed out waiting for the controller')
        return future.result()


def main(args=None):
    rclpy.init(args=args)
    node = Manipulator()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
