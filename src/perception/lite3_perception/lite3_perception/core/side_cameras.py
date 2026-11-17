"""Side-camera driver settings from config/side_cameras.yaml (spec section 5)."""

from dataclasses import dataclass
from typing import Any, Dict, List, Mapping, Optional

import yaml

SIDES = ('left', 'right')
CAMERA_KEYS = {'namespace', 'video_device', 'camera_frame_id',
               'camera_info_url'}
# Device paths are fixed by USB port in the container (spec section 5).
FORBIDDEN_DEVICE_PREFIXES = ('/dev/video', '/dev/v4l/')


class SideCameraError(ValueError):
    """Raised when side_cameras.yaml or an override is invalid."""


@dataclass(frozen=True)
class SideCameraNode:
    """One v4l2_camera_node to launch."""

    side: str
    namespace: str
    parameters: Dict[str, Any]


def load_side_cameras(path: str) -> Dict[str, Any]:
    """Read side_cameras.yaml and validate it."""
    with open(path, 'r', encoding='utf-8') as f:
        config = yaml.safe_load(f)
    validate(config)
    return config


def validate(config: Mapping[str, Any]) -> None:
    """Check the structure of a side-camera configuration."""
    if not isinstance(config, Mapping) or set(config) != {'cameras', 'driver'}:
        raise SideCameraError("top-level keys must be 'cameras' and 'driver'")
    cameras = config['cameras']
    if not isinstance(cameras, Mapping) or set(cameras) != set(SIDES):
        raise SideCameraError("cameras must have exactly 'left' and 'right'")
    for side in SIDES:
        cam = cameras[side]
        if not isinstance(cam, Mapping) or set(cam) != CAMERA_KEYS:
            raise SideCameraError(
                f'cameras.{side} must have keys {sorted(CAMERA_KEYS)}')
        _check_device(cam['video_device'], f'cameras.{side}.video_device')
    for key in ('namespace', 'video_device', 'camera_frame_id',
                'camera_info_url'):
        if cameras['left'][key] == cameras['right'][key]:
            raise SideCameraError(f'left and right share the same {key}')
    driver = config['driver']
    if not isinstance(driver, Mapping):
        raise SideCameraError('driver must be a mapping')
    overlap = set(driver) & CAMERA_KEYS
    if overlap:
        raise SideCameraError(
            f'per-camera keys not allowed in driver: {sorted(overlap)}')


def node_specs(config: Mapping[str, Any],
               device_overrides: Optional[Mapping[str, str]] = None
               ) -> List[SideCameraNode]:
    """
    Build the parameters of each driver node.

    device_overrides maps a side to a device path; an empty value keeps the
    configured device.
    """
    validate(config)
    overrides = dict(device_overrides or {})
    unknown = set(overrides) - set(SIDES)
    if unknown:
        raise SideCameraError(f'unknown sides in overrides: {sorted(unknown)}')
    specs = []
    for side in SIDES:
        cam = config['cameras'][side]
        params = dict(config['driver'])
        params['video_device'] = cam['video_device']
        params['camera_frame_id'] = cam['camera_frame_id']
        params['camera_info_url'] = cam['camera_info_url']
        if overrides.get(side):
            _check_device(overrides[side], f'{side}_device')
            params['video_device'] = overrides[side]
        specs.append(SideCameraNode(side, cam['namespace'], params))
    if specs[0].parameters['video_device'] == \
            specs[1].parameters['video_device']:
        raise SideCameraError('left and right use the same device')
    return specs


def _check_device(device: Any, where: str) -> None:
    if not isinstance(device, str) or not device.startswith('/dev/'):
        raise SideCameraError(f'{where} must be a /dev path')
    if device.startswith(FORBIDDEN_DEVICE_PREFIXES):
        raise SideCameraError(
            f'{where}: {device} is not available in the container; '
            'use /dev/camera1 or /dev/camera2')
