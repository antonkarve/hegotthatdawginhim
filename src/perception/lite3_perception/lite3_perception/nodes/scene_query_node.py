"""
Scene query node (SPEC_PERCEPTION.md section 6.4). P0 stub.

Answers every SceneRequest with one failed SceneResult per backend
(error "not_implemented"). No HTTP calls are made.
"""

from lite3_perception_interfaces.msg import SceneRequest, SceneResult
from rclpy.node import Node

from lite3_perception import internal_qos
from lite3_perception.nodes._competition import load_or_exit
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, INTEGER, STRING, STRING_ARRAY, declare_typed)

NOT_IMPLEMENTED = 'not_implemented'


class SceneQueryNode(Node):
    """The only client of the VLM backends."""

    def __init__(self) -> None:
        super().__init__('scene_query')
        self._params = declare_typed(self, {
            'scene_requests_topic': STRING,
            'scene_results_topic': STRING,
            'competition_path': STRING,
            'prompts_path': STRING,
            'backends': STRING_ARRAY,
            'max_queue': INTEGER,
            'timeout_s': DOUBLE,
            'retries': INTEGER,
            'fail_limit': INTEGER,
            'course_probe_period_s': DOUBLE,
            'cloud_cooldown_s': DOUBLE,
        })
        p = self._params
        self._competition = load_or_exit(self, p['competition_path'])
        self._results_pub = self.create_publisher(
            SceneResult, p['scene_results_topic'], internal_qos.INTERNAL)
        self._requests_sub = self.create_subscription(
            SceneRequest, p['scene_requests_topic'], self._on_request,
            internal_qos.INTERNAL)
        self.get_logger().info('scene_query stub started')

    def _on_request(self, msg: SceneRequest) -> None:
        for backend in self._params['backends']:
            result = SceneResult()
            result.header.stamp = self.get_clock().now().to_msg()
            result.request_id = msg.request_id
            result.backend = backend
            result.cell_x = msg.cell_x
            result.cell_y = msg.cell_y
            result.success = False
            result.error = NOT_IMPLEMENTED
            result.scene_type = 'none'
            self._results_pub.publish(result)


def main(args=None) -> None:
    """Run the scene query node."""
    run(SceneQueryNode, args)


if __name__ == '__main__':
    main()
