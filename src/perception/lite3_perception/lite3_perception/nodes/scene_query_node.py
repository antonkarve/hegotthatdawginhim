"""
Scene query node (SPEC_PERCEPTION.md section 6.4). P0 stub.

Serves the SceneQuery action and answers every goal with
success=false, error="not_implemented". No HTTP calls are made.
"""

from lite3_perception_interfaces.action import SceneQuery
from rclpy.action import ActionServer
from rclpy.node import Node

from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, INTEGER, STRING, declare_typed)

NOT_IMPLEMENTED = 'not_implemented'


class SceneQueryNode(Node):
    """The only client of the VLM server."""

    def __init__(self) -> None:
        super().__init__('scene_query')
        self._params = declare_typed(self, {
            'action_name': STRING,
            'server_url': STRING,
            'group_id': STRING,
            'timeout_s': DOUBLE,
            'retries': INTEGER,
            'health_period_s': DOUBLE,
            'mission_path': STRING,
            'prompts_path': STRING,
        })
        self._server = ActionServer(
            self, SceneQuery, self._params['action_name'], self._execute)
        self.get_logger().info('scene_query stub started')

    def _execute(self, goal_handle) -> SceneQuery.Result:
        goal_handle.abort()
        return SceneQuery.Result(success=False, error=NOT_IMPLEMENTED)

    def destroy_node(self) -> None:
        """Destroy the action server, then the node."""
        self._server.destroy()
        super().destroy_node()


def main(args=None) -> None:
    """Run the scene query node."""
    run(SceneQueryNode, args)


if __name__ == '__main__':
    main()
