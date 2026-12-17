"""Connects the state machine of mission.py to the other nodes."""
from moveit_msgs.action import MoveGroup
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String

from .mission import Mission
from .run import run


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager_node')
        self.mission = Mission()
        self.pubs = {'nav': self.create_publisher(String, 'nav_order', 10),
                     'arm': self.create_publisher(String, 'arm_order', 10)}
        self.state_pub = self.create_publisher(String, 'mission_state', 10)
        self.servers = [ActionClient(self, NavigateToPose, 'navigate_to_pose'),
                        ActionClient(self, MoveGroup, 'move_action')]
        self.create_subscription(String, 'pick_target', lambda _: self.on_event('command'), 10)
        self.create_subscription(String, 'mission_event', lambda m: self.on_event(m.data), 10)
        self.create_timer(0.2, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_event(self, event):
        self.apply(lambda: self.mission.event(event, self.now()))

    def tick(self):
        if self.mission.state == 'IDLE' and all(s.server_is_ready() for s in self.servers):
            self.on_event('ready')
        self.apply(lambda: self.mission.tick(self.now()))
        self.state_pub.publish(String(data=self.mission.state))

    def apply(self, step):
        before = self.mission.state
        orders = step()
        if self.mission.state != before:
            self.get_logger().info(f'{before} -> {self.mission.state}')
        for node, order in orders:
            self.pubs[node].publish(String(data=order))


def main():
    run(MissionManager)
