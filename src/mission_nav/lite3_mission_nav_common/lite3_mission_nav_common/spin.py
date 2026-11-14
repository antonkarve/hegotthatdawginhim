"""
Common entry point for the mission_nav nodes.

rclpy's own signal handler shuts the context down before the node is
destroyed, and destroying a node after that can segfault on Humble (seen in
the P0 launch tests). Here SIGINT and SIGTERM raise KeyboardInterrupt
instead, so the node is destroyed while the context is still valid.
"""

import signal
from typing import Callable, Optional

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

# Bounds how long a pending signal waits before it is raised, since Python
# handlers run only between executor waits.
SPIN_PERIOD_S = 0.1


def _raise_interrupt(signum, frame) -> None:
    raise KeyboardInterrupt


def run(node_factory: Callable[[], Node], args: Optional[list] = None) -> None:
    """Initialise rclpy, spin the node until interrupted, then clean up."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _raise_interrupt)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = node_factory()
        executor.add_node(node)
        while rclpy.ok():
            executor.spin_once(timeout_sec=SPIN_PERIOD_S)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
