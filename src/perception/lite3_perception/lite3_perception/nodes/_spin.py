"""Common entry point for the perception nodes."""

import signal
from typing import Callable

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def run(node_factory: Callable[[], Node], args=None) -> None:
    """Initialise rclpy, spin the node until shutdown, then clean up."""
    rclpy.init(args=args)
    node = None
    try:
        node = node_factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C (launch forwards one, a terminal may send another)
        # must not interrupt the cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
