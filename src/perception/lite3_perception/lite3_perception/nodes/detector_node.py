"""Detector node (SPEC_PERCEPTION.md section 6.1). P0 stub: I/O only."""

from lite3_interfaces.msg import MissionState
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

from lite3_perception import contract_qos
from lite3_perception.camera_io import subscribe_image
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    BOOL, DOUBLE, INTEGER, STRING, declare_cameras, declare_typed)

DETECTIONS_QOS_DEPTH = 10


class DetectorNode(Node):
    """Closed-set object detection on all cameras."""

    def __init__(self) -> None:
        super().__init__('detector')
        self._params = declare_typed(self, {
            'detections_topic_prefix': STRING,
            'debug_image_topic_prefix': STRING,
            'mission_state_topic': STRING,
            'classes_path': STRING,
            'class_map': STRING,
            'model_path': STRING,
            'device': STRING,
            'imgsz': INTEGER,
            'score_threshold': DOUBLE,
            'side_rate_reduced_hz': DOUBLE,
            'publish_debug_image': BOOL,
        })
        self._cameras = declare_cameras(self)
        self._mission_state = MissionState.STATE_UNKNOWN

        prefix = self._params['detections_topic_prefix']
        self._detection_pubs = {
            cam.name: self.create_publisher(
                Detection2DArray, f'{prefix}/{cam.name}',
                DETECTIONS_QOS_DEPTH)
            for cam in self._cameras
        }
        self._image_subs = [
            subscribe_image(self, cam, self._on_image)
            for cam in self._cameras
        ]
        self._state_sub = self.create_subscription(
            MissionState, self._params['mission_state_topic'],
            self._on_mission_state, contract_qos.MISSION_STATE)
        self.get_logger().info(
            'detector stub started for cameras: '
            + ', '.join(c.name for c in self._cameras))

    def _on_image(self, msg) -> None:
        pass

    def _on_mission_state(self, msg: MissionState) -> None:
        self._mission_state = msg.state


def main(args=None) -> None:
    """Run the detector node."""
    run(DetectorNode, args)


if __name__ == '__main__':
    main()
