"""Camera subscription helper shared by the perception nodes."""

from typing import Callable

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import Subscription
from sensor_msgs.msg import CompressedImage, Image

from lite3_perception.ros_params import CameraConfig


def subscribe_image(node: Node, camera: CameraConfig,
                    callback: Callable) -> Subscription:
    """Subscribe to a camera's images with the configured transport."""
    msg_type = CompressedImage if camera.transport == 'compressed' else Image
    return node.create_subscription(
        msg_type, camera.subscribed_image_topic, callback,
        qos_profile_sensor_data)
