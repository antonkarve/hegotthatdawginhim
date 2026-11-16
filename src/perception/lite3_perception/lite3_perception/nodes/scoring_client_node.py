"""
Scoring client node (SPEC_PERCEPTION.md section 6.6). P0 stub.

Answers every TaskSubmission with a TaskStatus of DRY_RUN and detail
"not_implemented". Nothing is sent to the scoring server and no health probe
runs. The start-up refusal for dry_run false with a placeholder group ID
(section 13.4) is implemented in P5, together with real delivery.
"""

from lite3_interfaces.msg import Report
from lite3_perception_interfaces.msg import TaskStatus, TaskSubmission
from rclpy.node import Node
from std_msgs.msg import String

from lite3_perception import contract_qos, internal_qos
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, DOUBLE_ARRAY, STRING, declare_typed)

NOT_IMPLEMENTED = 'not_implemented'


class ScoringClientNode(Node):
    """Deliver task results to the scoring server (transport only)."""

    def __init__(self) -> None:
        super().__init__('scoring_client')
        self._params = declare_typed(self, {
            'task_submissions_topic': STRING,
            'task_status_topic': STRING,
            'alerts_topic': STRING,
            'competition_path': STRING,
            'timeout_s': DOUBLE,
            'backoff_s': DOUBLE_ARRAY,
            'backoff_max_s': DOUBLE,
            'probe_period_s': DOUBLE,
            'dry_run': BOOL,
            'log_dir': STRING,
        })
        p = self._params
        self._competition = load_or_exit(self, p['competition_path'])
        self._status_pub = self.create_publisher(
            TaskStatus, p['task_status_topic'], internal_qos.TASKS)
        self._submissions_sub = self.create_subscription(
            TaskSubmission, p['task_submissions_topic'], self._on_submission,
            internal_qos.TASKS)
        self._alerts_pub = self.create_publisher(
            String, p['alerts_topic'], contract_qos.ALERTS)
        self.get_logger().info('scoring_client stub started; nothing is sent')

    def _on_submission(self, msg: TaskSubmission) -> None:
        status = TaskStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.task_id = msg.task_id
        status.status = Report.STATUS_DRY_RUN
        status.detail = NOT_IMPLEMENTED
        status.attempts = 0
        self._status_pub.publish(status)


def main(args=None) -> None:
    """Run the scoring client node."""
    run(ScoringClientNode, args)


if __name__ == '__main__':
    main()
