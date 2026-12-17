"""Start a node and stop quietly on Ctrl+C."""
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor


def run(node_class):
    rclpy.init()
    executor = MultiThreadedExecutor(4) if node_class.__name__ == 'Manipulation' else None
    try:
        rclpy.spin(node_class(), executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
