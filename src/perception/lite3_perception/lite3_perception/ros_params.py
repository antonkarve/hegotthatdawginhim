"""
Parameter helpers shared by the perception nodes.

Parameters are declared with a type and no default, so every value must come
from the package's config/ YAML (or the launch file).
"""

from dataclasses import dataclass
from typing import Any, Dict, List

from rclpy.node import Node
from rclpy.parameter import Parameter

STRING = Parameter.Type.STRING
DOUBLE = Parameter.Type.DOUBLE
INTEGER = Parameter.Type.INTEGER
BOOL = Parameter.Type.BOOL
DOUBLE_ARRAY = Parameter.Type.DOUBLE_ARRAY
STRING_ARRAY = Parameter.Type.STRING_ARRAY
INTEGER_ARRAY = Parameter.Type.INTEGER_ARRAY


def declare_typed(node: Node, specs: Dict[str, Parameter.Type]) -> Dict[str, Any]:
    """
    Declare typed parameters and return their values by name.

    Raises ParameterUninitializedException if a value is missing from config.
    """
    for name, ptype in specs.items():
        node.declare_parameter(name, ptype)
    return {name: node.get_parameter(name).value for name in specs}


@dataclass
class CameraConfig:
    """One camera entry from config/cameras.yaml."""

    name: str
    image_topic: str
    transport: str
    info_topic: str
    optical_frame: str
    hfov_deg: float
    detector_rate_hz: float

    @property
    def subscribed_image_topic(self) -> str:
        """Topic actually subscribed to, given the transport."""
        if self.transport == 'compressed':
            return self.image_topic + '/compressed'
        return self.image_topic


def declare_cameras(node: Node) -> List[CameraConfig]:
    """Declare the camera parameters from config/cameras.yaml."""
    names = declare_typed(node, {'cameras.names': STRING_ARRAY})['cameras.names']
    cameras = []
    for name in names:
        p = f'cameras.{name}.'
        v = declare_typed(node, {
            p + 'image_topic': STRING,
            p + 'transport': STRING,
            p + 'info_topic': STRING,
            p + 'optical_frame': STRING,
            p + 'hfov_deg': DOUBLE,
            p + 'detector_rate_hz': DOUBLE,
        })
        if v[p + 'transport'] not in ('raw', 'compressed'):
            raise ValueError(
                f"cameras.{name}.transport must be 'raw' or 'compressed'")
        cameras.append(CameraConfig(
            name=name,
            image_topic=v[p + 'image_topic'],
            transport=v[p + 'transport'],
            info_topic=v[p + 'info_topic'],
            optical_frame=v[p + 'optical_frame'],
            hfov_deg=v[p + 'hfov_deg'],
            detector_rate_hz=v[p + 'detector_rate_hz'],
        ))
    return cameras
