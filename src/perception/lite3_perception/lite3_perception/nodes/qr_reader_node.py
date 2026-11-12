"""QR reader node (SPEC_PERCEPTION.md section 6.3). P0 stub: I/O only."""

from lite3_perception_interfaces.msg import QrDecode
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray

from lite3_perception.camera_io import subscribe_image
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, INTEGER, STRING, declare_cameras, declare_typed)

QOS_DEPTH = 10


class QrReaderNode(Node):
    """Decode QR codes inside qr_code detections."""

    def __init__(self) -> None:
        super().__init__('qr_reader')
        self._params = declare_typed(self, {
            'detections_topic_prefix': STRING,
            'qr_topic': STRING,
            'crop_margin': DOUBLE,
            'min_box_px': INTEGER,
        })
        self._cameras = declare_cameras(self)

        self._qr_pub = self.create_publisher(
            QrDecode, self._params['qr_topic'], QOS_DEPTH)
        prefix = self._params['detections_topic_prefix']
        self._detection_subs = [
            self.create_subscription(
                Detection2DArray, f'{prefix}/{cam.name}',
                self._on_detections, QOS_DEPTH)
            for cam in self._cameras
        ]
        self._image_subs = [
            subscribe_image(self, cam, self._on_image)
            for cam in self._cameras
        ]
        self.get_logger().info('qr_reader stub started')

    def _on_detections(self, msg: Detection2DArray) -> None:
        pass

    def _on_image(self, msg) -> None:
        pass


def main(args=None) -> None:
    """Run the QR reader node."""
    run(QrReaderNode, args)


if __name__ == '__main__':
    main()
