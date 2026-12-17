"""/voice_command (a sentence) -> /pick_target (a colour)."""
from rclpy.node import Node
from std_msgs.msg import String

from .parsing import parse
from .run import run


class CommandParser(Node):
    def __init__(self):
        super().__init__('command_parser_node')
        self.pub = self.create_publisher(String, 'pick_target', 10)
        self.create_subscription(String, 'voice_command', self.on_sentence, 10)

    def on_sentence(self, msg):
        colour = parse(msg.data)
        if colour is None:
            self.get_logger().info(f'Not a pick command: "{msg.data}"')
            return
        self.get_logger().info(f'"{msg.data}" -> {colour} cube')
        self.pub.publish(String(data=colour))


def main():
    run(CommandParser)
