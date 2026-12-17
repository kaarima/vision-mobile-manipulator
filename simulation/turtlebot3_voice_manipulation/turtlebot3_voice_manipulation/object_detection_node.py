"""Camera image + wanted colour -> position of the cube in the robot frame.

Also says when the cube is in the hand (cube_in_the_air).
"""
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .run import run
from .vision import find_cube, is_in_hand, pixel_to_floor


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                     [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                     [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])


class ObjectDetection(Node):
    def __init__(self):
        super().__init__('object_detection_node')
        self.camera_frame = self.declare_parameter('camera_frame', 'camera_rgb_optical_frame').value
        self.cube_size = self.declare_parameter('cube_size', 0.04).value
        self.colour = None
        self.k = None
        self.pose = None
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

        self.point_pub = self.create_publisher(PointStamped, 'detected_object', 10)
        self.air_pub = self.create_publisher(Bool, 'cube_in_the_air', 10)
        self.debug_pub = self.create_publisher(Image, 'object_detection/image', 1)
        self.create_subscription(String, 'pick_target', self.on_target, 10)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'image_raw', self.on_image, qos_profile_sensor_data)

    def on_target(self, msg):
        self.colour = msg.data

    def on_info(self, msg):
        self.k = np.array(msg.k).reshape(3, 3)

    def camera_pose(self):
        if self.pose is None:                          # the camera is fixed on the robot
            t = self.tf.lookup_transform('base_footprint', self.camera_frame, rclpy.time.Time()).transform
            self.pose = (rotation_matrix(t.rotation),
                         np.array([t.translation.x, t.translation.y, t.translation.z]))
        return self.pose

    def on_image(self, msg):
        if self.colour is None or self.k is None:
            return
        try:
            rotation, position = self.camera_pose()
        except TransformException:
            return
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        box = find_cube(image, self.colour)
        if box is None:
            return
        x, y, w, h = box
        self.air_pub.publish(Bool(data=is_in_hand(box, self.k, rotation, self.cube_size)))
        floor = pixel_to_floor(x + w / 2, y + h / 2, self.k, rotation, position, self.cube_size / 2)
        if floor is None:
            return

        point = PointStamped()
        point.header.stamp = msg.header.stamp
        point.header.frame_id = 'base_footprint'
        point.point.x, point.point.y = floor
        point.point.z = self.cube_size / 2
        self.point_pub.publish(point)

        if self.debug_pub.get_subscription_count():
            cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(image, f'{self.colour} x={floor[0]:.2f} y={floor[1]:.2f} m', (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(image, 'bgr8', msg.header))


def main():
    run(ObjectDetection)
