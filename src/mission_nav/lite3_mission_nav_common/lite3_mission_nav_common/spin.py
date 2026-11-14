"""Common entry point for the mission_nav nodes."""

from typing import Callable, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def run(node_factory: Callable[[], Node], args: Optional[list] = None) -> None:
    """Initialise rclpy, spin the node until shutdown, then clean up."""
    rclpy.init(args=args)
    node = None
    try:
        node = node_factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
