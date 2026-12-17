"""Send a command without a microphone: ros2 run ... say "pick the red cube"."""
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    sentence = ' '.join(a for a in sys.argv[1:] if not a.startswith('--')) or 'pick the red cube'
    rclpy.init()
    node = Node('say')
    pub = node.create_publisher(String, 'voice_command', 10)
    while pub.get_subscription_count() == 0:
        node.get_logger().info('Waiting for command_parser_node...', once=True)
        rclpy.spin_once(node, timeout_sec=0.2)
    pub.publish(String(data=sentence))
    pub.wait_for_all_acked()
    print('Sent:', sentence)
