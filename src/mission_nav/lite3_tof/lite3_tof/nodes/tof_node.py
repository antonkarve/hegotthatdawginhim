"""
ToF node (SPEC_MISSION_NAV.md 5.11; PLAN_P4_MISSION_NAV.md task 2).

Reads the ESP32 serial stream (core/serial_protocol.py) and publishes the
8 x 8 VL53L7CX distances as a 32FC1 image in metres, NaN for invalid zones.
Reading is non-blocking in a timer (AGENTS.md 9: never block the executor);
on a serial error the port is closed and reopened every reconnect_period_s.
With serial_enabled false (sensor not mounted) the port is never opened.
"""

import array
import math
from typing import Optional

from lite3_mission_nav_common.ros_params import (
    BOOL, DOUBLE, INTEGER, INTEGER_ARRAY, STRING, declare_typed)
from lite3_mission_nav_common.spin import run
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from lite3_tof.core.serial_protocol import Frame, FrameParser

try:
    import serial                      # pyserial (python3-serial)
except ImportError:                    # checked when the port is opened
    serial = None

READ_CHUNK = 4096


class TofNode(Node):
    """Publishes VL53L7CX distances as a 32FC1 image in metres."""

    def __init__(self) -> None:
        super().__init__('tof_node')
        p = self._params = declare_typed(self, {
            'tof_topic': STRING,
            'serial_enabled': BOOL,
            'port': STRING,
            'baud': INTEGER,
            'frame_id': STRING,
            'reconnect_period_s': DOUBLE,
            'read_period_s': DOUBLE,
            'valid_status': INTEGER_ARRAY,
            'min_range_m': DOUBLE,
            'max_range_m': DOUBLE,
            'warn_throttle_s': DOUBLE,
        })
        if p['read_period_s'] <= 0.0 or p['reconnect_period_s'] <= 0.0:
            raise ValueError('read_period_s and reconnect_period_s > 0')
        self._pub = self.create_publisher(Image, p['tof_topic'],
                                          qos_profile_sensor_data)
        self._parser = FrameParser()
        self._port = None
        self._last_open_try = -math.inf
        self._last_seq: Optional[int] = None
        self.frames = 0
        if p['serial_enabled']:
            self._timer = self.create_timer(p['read_period_s'], self._poll)
            self.get_logger().info(f'tof_node reading {p["port"]} at '
                                   f'{p["baud"]} baud')
        else:
            self.get_logger().info('tof_node: serial disabled '
                                   '(serial_enabled false)')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _open(self) -> None:
        p = self._params
        now = self._now()
        if now - self._last_open_try < p['reconnect_period_s']:
            return
        self._last_open_try = now
        if serial is None:
            self.get_logger().error('pyserial not installed (python3-serial)',
                                    throttle_duration_sec=p['warn_throttle_s'])
            return
        try:
            self._port = serial.Serial(p['port'], p['baud'], timeout=0)
            self._parser = FrameParser()
            self.get_logger().info(f'opened {p["port"]}')
        except (serial.SerialException, OSError) as exc:
            self._port = None
            self.get_logger().warn(f'cannot open {p["port"]}: {exc}',
                                   throttle_duration_sec=p['warn_throttle_s'])

    def _close(self, why: str) -> None:
        self.get_logger().warn(f'serial lost ({why}); reconnecting',
                               throttle_duration_sec=self._params[
                                   'warn_throttle_s'])
        try:
            self._port.close()
        except Exception:              # closing a dead port may fail too
            pass
        self._port = None

    def _poll(self) -> None:
        if self._port is None:
            self._open()
            if self._port is None:
                return
        try:
            data = self._port.read(READ_CHUNK)
        except (serial.SerialException, OSError) as exc:
            self._close(str(exc))
            return
        for frame in self._parser.feed(data):
            self._publish(frame)

    def _publish(self, frame: Frame) -> None:
        p = self._params
        n = len(frame.distances_mm)
        side = int(round(math.sqrt(n)))
        ranges = frame.ranges_m(p['valid_status'], p['min_range_m'],
                                p['max_range_m'])
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = p['frame_id']
        msg.height = msg.width = side
        msg.encoding = '32FC1'
        msg.is_bigendian = 0
        msg.step = 4 * side
        msg.data = array.array('f', ranges).tobytes()
        self._pub.publish(msg)
        if self._last_seq is not None and \
                frame.seq != (self._last_seq + 1) & 0xFFFF:
            self.get_logger().debug(f'frame gap: {self._last_seq} -> '
                                    f'{frame.seq}')
        self._last_seq = frame.seq
        self.frames += 1

    def destroy_node(self) -> None:
        """Close the port, then destroy the node."""
        if self._port is not None:
            try:
                self._port.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None) -> None:
    """Run the ToF node."""
    run(TofNode, args)


if __name__ == '__main__':
    main()
