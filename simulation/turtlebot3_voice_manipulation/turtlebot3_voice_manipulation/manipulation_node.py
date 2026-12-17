"""Pick the cube: MoveIt 2 moves the arm, the gripper controller closes the fingers.

Gazebo moves the fingers by position: they never stall on an object, so their
position does not prove that the cube is held. We look with the camera instead.
"""
import threading
import time

from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import Bool, String

from .arm_ik import plan_pick
from .run import run

HOME = [0.0, -1.0, 0.7, 0.3]       # folded, same as "home" in the MoveIt config
OPEN = 0.015                       # finger joint (m)
FINGER_ZERO = 0.021                # each finger is this far from the middle at joint = 0


class GraspError(Exception):
    pass


class Manipulation(Node):
    def __init__(self):
        super().__init__('manipulation_node')
        self.lift = self.declare_parameter('lift', 0.12).value
        self.speed = self.declare_parameter('speed', 0.2).value
        # The fingertips reach 2 cm past the grasp point: aim above the centre to clear the floor
        self.above_centre = self.declare_parameter('above_centre', 0.010).value
        self.cube_size = self.declare_parameter('cube_size', 0.04).value
        self.squeeze = self.declare_parameter('squeeze', 0.001).value     # each side (m)
        self.cube = None
        self.lifted_at = 0.0
        self.busy = threading.Lock()

        group = ReentrantCallbackGroup()
        self.arm = ActionClient(self, MoveGroup, 'move_action', callback_group=group)
        self.gripper = ActionClient(self, GripperCommand, 'gripper_controller/gripper_cmd',
                                    callback_group=group)
        self.events = self.create_publisher(String, 'mission_event', 10)
        self.create_subscription(PointStamped, 'grasp_target', self.on_cube, 10)
        self.create_subscription(Bool, 'cube_in_the_air', self.on_lifted, 10)
        self.create_subscription(String, 'arm_order', self.on_order, 10)

    def on_cube(self, msg):
        self.cube = msg.point

    def on_lifted(self, msg):
        if msg.data:
            self.lifted_at = time.monotonic()

    def on_order(self, msg):
        # The sequence waits for the arm, so it runs outside the ROS callbacks.
        threading.Thread(target=self.run, args=(msg.data,), daemon=True).start()

    def run(self, order):
        """Orders: grasp, home (fold the arm), release (open the fingers)."""
        with self.busy:
            try:
                if order == 'grasp':
                    self.grasp()
                    self.events.publish(String(data='arm_done'))
                elif order == 'home':
                    self.move_arm(HOME)
                elif order == 'release':
                    self.move_gripper(OPEN)
            except GraspError as error:
                self.get_logger().error(str(error))
                if order == 'grasp':
                    self.events.publish(String(data='arm_failed'))

    def grasp(self):
        # The order and the position are two messages: the position may come second.
        for _ in range(40):
            if self.cube is not None:
                break
            time.sleep(0.05)
        if self.cube is None:
            raise GraspError('No cube position')
        x, y, z = self.cube.x, self.cube.y, self.cube.z + self.above_centre
        self.cube = None                                 # never reuse an old position
        plan = plan_pick(x, y, z, lift=self.lift)
        if plan is None:
            raise GraspError(f'Cube out of reach at x={x:.2f}, y={y:.2f}')
        above, at_cube, lifted = plan

        self.get_logger().info(f'Grasping at x={x:.3f}, y={y:.3f}')
        self.move_gripper(OPEN)
        self.move_arm(above)
        self.move_arm(at_cube)
        self.move_gripper(self.cube_size / 2 - FINGER_ZERO - self.squeeze)
        time.sleep(0.5)
        self.move_arm(lifted)
        time.sleep(2.0)
        if time.monotonic() - self.lifted_at > 1.0:
            raise GraspError('The camera does not see the cube in the air')

    # ------------------------------------------------------------ actions
    def call(self, client, goal, timeout=40.0):
        """Send a goal and wait for its result."""
        if not client.wait_for_server(timeout_sec=10.0):
            raise GraspError('An action server is missing: is MoveIt running?')
        done = threading.Event()
        box = {}

        def on_result(future):
            box['result'] = future.result().result
            done.set()

        def on_accept(future):
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(on_result)
            else:
                done.set()

        client.send_goal_async(goal).add_done_callback(on_accept)
        if not done.wait(timeout) or 'result' not in box:
            raise GraspError('An arm or gripper order was refused or took too long')
        return box['result']

    def move_arm(self, q):
        goal = MoveGroup.Goal()
        goal.request.group_name = 'arm'
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = self.speed
        goal.request.max_acceleration_scaling_factor = self.speed
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=f'joint{i + 1}', position=float(angle),
                            tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
            for i, angle in enumerate(q)])]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        code = self.call(self.arm, goal).error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise GraspError(f'MoveIt error {code}')

    def move_gripper(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = position
        self.call(self.gripper, goal)


def main():
    run(Manipulation)
