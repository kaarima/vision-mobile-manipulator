"""Drive to the cube in two steps.

1. Nav2 plans a path around obstacles and stops about half a metre away.
2. Nav2 is not precise enough for a grasp, so the camera guides the last part,
   like the real robot does. The arm only reaches the floor up to 25 cm ahead,
   and the camera cannot see a cube that close. So we remember where the cube is
   in the odometry frame and drive the last centimetres from memory.
"""
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from .run import run
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


def clamp(value, limit):
    return max(-limit, min(limit, value))


class Navigation(Node):
    def __init__(self):
        super().__init__('navigation_node')
        self.standoff = self.declare_parameter('standoff', 0.55).value    # where Nav2 stops (m)
        self.grasp_x = self.declare_parameter('grasp_x', 0.22).value      # cube ahead of the robot centre
        self.mode = 'stopped'      # stopped, search, nav2, approach
        self.cube = None           # last detection, in base_footprint
        self.cube_time = None
        self.see_from = self.declare_parameter('see_from', 0.33).value    # closer: use the memory (m)
        self.memory = None         # cube in the odometry frame
        self.centred = 0
        self.goal = None

        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.nav2 = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.events = self.create_publisher(String, 'mission_event', 10)
        self.target = self.create_publisher(PointStamped, 'grasp_target', 10)
        self.create_subscription(PointStamped, 'detected_object', self.on_cube, 10)
        self.create_subscription(String, 'nav_order', self.on_order, 10)
        self.create_timer(0.05, self.tick)

    def report(self, event):
        self.get_logger().info(event)
        self.events.publish(String(data=event))

    def on_cube(self, msg):
        self.cube, self.cube_time = msg, self.get_clock().now()

    def cube_age(self):
        if self.cube_time is None:
            return math.inf
        return (self.get_clock().now() - self.cube_time).nanoseconds / 1e9

    def on_order(self, msg):
        if msg.data == 'search':
            self.cube_time = None                       # forget the previous cube
            self.mode = 'search'
        elif msg.data == 'go':
            self.start_nav2()
        elif msg.data == 'stop':
            if self.goal is not None:
                self.goal.cancel_goal_async()
            self.halt()

    def halt(self):
        self.mode = 'stopped'
        self.cmd.publish(Twist())

    # ------------------------------------------------------------ 1. Nav2
    def start_nav2(self):
        self.cmd.publish(Twist())
        if math.hypot(self.cube.point.x, self.cube.point.y) < self.standoff + 0.15:
            self.start_approach()                       # already close enough
            return
        try:
            to_map = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException as error:
            self.get_logger().error(str(error))
            self.halt()
            self.report('nav_failed')
            return
        cube = do_transform_point(self.cube, to_map).point
        robot = to_map.transform.translation
        heading = math.atan2(cube.y - robot.y, cube.x - robot.x)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = cube.x - self.standoff * math.cos(heading)
        goal.pose.pose.position.y = cube.y - self.standoff * math.sin(heading)
        goal.pose.pose.orientation.z = math.sin(heading / 2)
        goal.pose.pose.orientation.w = math.cos(heading / 2)
        self.get_logger().info(f'Cube at ({cube.x:.2f}, {cube.y:.2f}) in the map, Nav2 goal sent')
        self.mode = 'nav2'
        self.nav2.send_goal_async(goal).add_done_callback(self.on_goal_answer)

    def on_goal_answer(self, future):
        self.goal = future.result()
        if not self.goal.accepted:
            self.halt()
            self.report('nav_failed')
            return
        self.goal.get_result_async().add_done_callback(self.on_nav2_done)

    def on_nav2_done(self, future):
        self.goal = None
        if self.mode != 'nav2':
            return                                      # we were told to stop
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.start_approach()
        else:
            self.halt()
            self.report('nav_failed')

    # ---------------------------------------------------------- 2. camera
    def start_approach(self):
        self.get_logger().info('Last part: guided by the camera')
        self.centred = 0
        self.memory = None
        self.mode = 'approach'

    def tick(self):
        order = Twist()
        if self.mode == 'search':
            if self.cube_age() < 0.3:
                self.halt()
                self.report('found')
                return
            order.angular.z = 0.4
        elif self.mode == 'approach':
            cube = self.where_is_cube()
            if cube is None and self.cube_age() < 0.5:
                order.linear.x = -0.05                  # too close to measure: back up
            elif cube is None:
                order.angular.z = 0.3                   # not seen: look around
            else:
                ahead = cube.point.x - self.grasp_x
                angle = math.atan2(cube.point.y, cube.point.x)
                order.angular.z = clamp(1.5 * angle, 0.5)
                if abs(angle) < 0.3:
                    order.linear.x = clamp(0.6 * ahead, 0.12)
                self.centred = self.centred + 1 if abs(ahead) < 0.012 and abs(angle) < 0.05 else 0
                if self.centred >= 10:                  # steady for half a second
                    self.halt()
                    self.target.publish(cube)
                    self.report('nav_done')
                    return
        else:
            return
        self.cmd.publish(order)

    def where_is_cube(self):
        """Cube in the robot frame: from the camera when far, from memory when near."""
        try:
            if self.cube_age() < 0.5 and self.cube.point.x > self.see_from:
                # Where the robot was when the picture was taken, not where it is now
                then = rclpy.time.Time.from_msg(self.cube.header.stamp)
                self.memory = do_transform_point(
                    self.cube, self.tf.lookup_transform('odom', 'base_footprint', then))
        except TransformException:
            pass                                        # keep the previous memory
        if self.memory is None:
            return None
        try:
            to_robot = self.tf.lookup_transform('base_footprint', 'odom', rclpy.time.Time())
        except TransformException:
            return None
        return do_transform_point(self.memory, to_robot)


def main():
    run(Navigation)
