"""Lidar fusion node (SPEC_PERCEPTION.md section 6.2). P0 stub: I/O only."""

from lite3_perception_interfaces.msg import LocatedDetectionArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, PointCloud2
from vision_msgs.msg import Detection2DArray

from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import (
    DOUBLE, INTEGER, STRING, declare_cameras, declare_typed)

QOS_DEPTH = 10


class LidarFusionNode(Node):
    """Give each detection an arena position, camera position, range and top height."""

    def __init__(self) -> None:
        super().__init__('lidar_fusion')
        self._params = declare_typed(self, {
            'detections_topic_prefix': STRING,
            'located_topic': STRING,
            'rejected_topic': STRING,
            'cloud_topic': STRING,
            'cloud_accumulation_s': DOUBLE,
            'box_shrink': DOUBLE,
            'cluster_tolerance_m': DOUBLE,
            'min_cluster_points': INTEGER,
            'survivor_max_top_height_m': DOUBLE,
            'arena_frame': STRING,
        })
        self._cameras = declare_cameras(self)

        self._located_pub = self.create_publisher(
            LocatedDetectionArray, self._params['located_topic'], QOS_DEPTH)
        self._rejected_pub = self.create_publisher(
            LocatedDetectionArray, self._params['rejected_topic'], QOS_DEPTH)

        prefix = self._params['detections_topic_prefix']
        self._detection_subs = [
            self.create_subscription(
                Detection2DArray, f'{prefix}/{cam.name}',
                self._on_detections, QOS_DEPTH)
            for cam in self._cameras
        ]
        self._info_subs = [
            self.create_subscription(
                CameraInfo, cam.info_topic, self._on_camera_info,
                qos_profile_sensor_data)
            for cam in self._cameras
        ]
        self._cloud_sub = self.create_subscription(
            PointCloud2, self._params['cloud_topic'], self._on_cloud,
            qos_profile_sensor_data)
        self.get_logger().info('lidar_fusion stub started')

    def _on_detections(self, msg: Detection2DArray) -> None:
        pass

    def _on_camera_info(self, msg: CameraInfo) -> None:
        pass

    def _on_cloud(self, msg: PointCloud2) -> None:
        pass


def main(args=None) -> None:
    """Run the lidar fusion node."""
    run(LidarFusionNode, args)


if __name__ == '__main__':
    main()
