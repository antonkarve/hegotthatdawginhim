"""
Static side-camera frames from config/calibration/extrinsics.yaml.

docs/SPEC.md section 6.3: perception is the only source of cam_<side> and
cam_<side>_optical_frame. Cameras marked measured: false are not published.
"""

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from lite3_perception.core.extrinsics import ExtrinsicsError, load, static_frames
from lite3_perception.nodes._spin import run
from lite3_perception.ros_params import declare_typed, STRING


class StaticFramesNode(Node):
    """Publish the side-camera mount transforms once, latched."""

    def __init__(self) -> None:
        super().__init__('static_frames')
        path = declare_typed(self, {'extrinsics_path': STRING})['extrinsics_path']
        try:
            parent, mounts = load(path)
        except ExtrinsicsError as e:
            self.get_logger().fatal(f'extrinsics not usable: {e}')
            raise SystemExit(1) from e
        frames = static_frames(parent, mounts)
        for m in mounts:
            if not m.measured:
                self.get_logger().warn(
                    f'{m.name} camera mount not measured: {m.frame} is not '
                    'published, so its detections get no position')
        self._broadcaster = StaticTransformBroadcaster(self)
        now = self.get_clock().now().to_msg()
        msgs = []
        for f in frames:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = f.parent
            t.child_frame_id = f.child
            (t.transform.translation.x, t.transform.translation.y,
             t.transform.translation.z) = f.translation
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = f.quaternion
            msgs.append(t)
        if msgs:
            self._broadcaster.sendTransform(msgs)
        measured = [m.name for m in mounts if m.measured]
        self.get_logger().info(
            f'static_frames: {len(msgs)} transforms from {path}; measured: '
            f'{", ".join(measured) or "none"}')


def main(args=None) -> None:
    """Run the static frames node."""
    run(StaticFramesNode, args)


if __name__ == '__main__':
    main()
