"""
Common entry point for the mission_nav nodes.

rclpy's own signal handler shuts the context down before the node is
destroyed, and destroying a node after that can segfault on Humble (seen in
the P0 launch tests). Here SIGINT and SIGTERM raise KeyboardInterrupt
instead, so the node is destroyed while the context is still valid (and,
for the locomotion manager, zero velocity is sent first).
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


_stopping = False


def _raise_interrupt(signum, frame) -> None:
    global _stopping
    # Only the first signal interrupts. A second one (Ctrl-C reaches the
    # whole process group and ros2 launch forwards it again) must not cut
    # the cleanup short, e.g. the locomotion manager's zero-velocity burst
    # (seen 2026-11-21, part C).
    if _stopping:
        return
    _stopping = True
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
            try:
                executor.spin_once(timeout_sec=SPIN_PERIOD_S)
            except RuntimeError:
                # A KeyboardInterrupt raised by the signal handler while
                # rclpy converts a message surfaces as RuntimeError ("Unable
                # to convert call argument to Python object"); after a stop
                # signal it is the shutdown, not a fault.
                if _stopping:
                    break
                raise
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
