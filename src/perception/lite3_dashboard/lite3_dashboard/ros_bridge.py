"""
ROS side of the dashboard: subscriptions only, spun in a background thread.

The node publishes nothing of its own (rosout logging is disabled; rclpy's
/parameter_events publisher cannot be removed and carries nothing we send).
"""

import threading
import time
from typing import Mapping

from lite3_interfaces.msg import LaunchStatus, MissionState, Report
from lite3_perception_interfaces.msg import TaskStatus
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header, String

from .core.model import LaunchInfo, LOG_LEVELS, RunModel


def _qos(depth: int, latched: bool) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=(DurabilityPolicy.TRANSIENT_LOCAL if latched
                    else DurabilityPolicy.VOLATILE))


def _stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class DashboardNode(Node):
    """Feeds the RunModel from the contract and perception topics."""

    def __init__(self, model: RunModel, topics: Mapping[str, str],
                 rosout_min_level: int = 30) -> None:
        """Subscribe to the configured topics (contract QoS, docs/SPEC.md 7.1)."""
        super().__init__('lite3_dashboard', enable_rosout=False,
                         start_parameter_services=False)
        self._m = model
        self._min_level = int(rosout_min_level)
        sub = self.create_subscription
        sub(MissionState, topics['mission_state'], self._on_state, _qos(1, True))
        sub(Header, topics['mission_start'], self._on_start, _qos(1, True))
        sub(LaunchStatus, topics['launch_status'], self._on_launch, _qos(1, True))
        sub(Report, topics['reports'], self._on_report, _qos(20, True))
        sub(TaskStatus, topics['task_status'], self._on_task_status, _qos(20, True))
        sub(String, topics['alerts'], self._on_alert, _qos(20, True))
        sub(Log, topics['rosout'], self._on_rosout, _qos(100, False))

    def _on_state(self, msg: MissionState) -> None:
        self._m.on_mission_state(msg.state, time.time())

    def _on_start(self, msg: Header) -> None:
        self._m.on_mission_start(_stamp_s(msg), time.time())

    def _on_launch(self, msg: LaunchStatus) -> None:
        self._m.on_launch_status(LaunchInfo(
            status=msg.status, error_px=msg.error_px, confidence=msg.confidence,
            reason=msg.reason), time.time())

    def _on_report(self, msg: Report) -> None:
        self._m.on_report(
            msg.task_id, time.time(), task_type=msg.task_type,
            scene_type=msg.scene_type, label=msg.label,
            cell=(msg.cell_x, msg.cell_y) if msg.has_cell else None,
            message=msg.message, score=float(msg.score), status=int(msg.status),
            detail=msg.detail)

    def _on_task_status(self, msg: TaskStatus) -> None:
        self._m.on_task_status(msg.task_id, msg.attempts, msg.payload_json, time.time())

    def _on_alert(self, msg: String) -> None:
        self._m.on_alert('perception/alerts', 'ALERT', msg.data, time.time())

    def _on_rosout(self, msg: Log) -> None:
        if msg.level < self._min_level:
            return
        level = LOG_LEVELS.get(msg.level, str(msg.level))
        self._m.on_alert(msg.name, level, msg.msg, time.time())


class RosThread:
    """Owns rclpy, the node and its executor thread."""

    def __init__(self, model: RunModel, topics: Mapping[str, str],
                 rosout_min_level: int = 30) -> None:
        """Initialise rclpy and create the node; call start() to spin."""
        if not rclpy.ok():
            rclpy.init()
        self.node = DashboardNode(model, topics, rosout_min_level)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass

    def start(self) -> None:
        """Start spinning in the background."""
        self._thread.start()

    def stop(self) -> None:
        """Stop spinning and shut rclpy down."""
        self._executor.shutdown(timeout_sec=1.0)
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self._thread.join(timeout=2.0)
