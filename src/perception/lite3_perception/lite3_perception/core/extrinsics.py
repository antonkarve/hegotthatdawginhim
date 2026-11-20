"""
Side-camera mounts from config/calibration/extrinsics.yaml.

docs/SPEC.md section 6.3: perception publishes base_link -> cam_<side> and
cam_<side> -> cam_<side>_optical_frame, and no other source does. ROS-free.
A camera with measured: false is not published, so lidar fusion gets no
transform rather than a wrong one.
"""

from dataclasses import dataclass
import math
from typing import Any, List, Mapping, Tuple

import numpy as np
import yaml

from lite3_perception.core.projection import matrix_quaternion, rpy_matrix

# Optical frame (z forward, x right, y down) inside a body-style mount frame
# (x forward, y left, z up), REP 103.
OPTICAL_IN_MOUNT = np.array([[0.0, 0.0, 1.0],
                             [-1.0, 0.0, 0.0],
                             [0.0, -1.0, 0.0]])
_CAMERA_KEYS = {'frame', 'optical_frame', 'measured', 'source', 'xyz',
                'rpy_deg'}


class ExtrinsicsError(ValueError):
    """Raised for an invalid extrinsics file."""


@dataclass(frozen=True)
class StaticFrame:
    """One static transform: parent -> child."""

    parent: str
    child: str
    translation: Tuple[float, float, float]
    quaternion: Tuple[float, float, float, float]


@dataclass(frozen=True)
class CameraMount:
    """One side camera's mount."""

    name: str
    frame: str
    optical_frame: str
    measured: bool
    source: str
    xyz: Tuple[float, float, float]
    rpy_deg: Tuple[float, float, float]

    def mount_matrix(self) -> np.ndarray:
        """Rotation of the mount frame in the parent frame."""
        r, p, y = (math.radians(a) for a in self.rpy_deg)
        return rpy_matrix(r, p, y)


def _triple(value: Any, what: str) -> Tuple[float, float, float]:
    if (not isinstance(value, (list, tuple)) or len(value) != 3
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                       and math.isfinite(v) for v in value)):
        raise ExtrinsicsError(f'{what} must be three finite numbers')
    return float(value[0]), float(value[1]), float(value[2])


def parse(config: Mapping[str, Any]) -> Tuple[str, List[CameraMount]]:
    """Validate an extrinsics mapping; return (parent frame, mounts)."""
    if not isinstance(config, Mapping) or set(config) != {'parent_frame',
                                                          'cameras'}:
        raise ExtrinsicsError("top-level keys must be 'parent_frame' and "
                              "'cameras'")
    parent = config['parent_frame']
    if not isinstance(parent, str) or not parent:
        raise ExtrinsicsError('parent_frame must be a frame name')
    cameras = config['cameras']
    if not isinstance(cameras, Mapping) or not cameras:
        raise ExtrinsicsError('cameras must be a non-empty mapping')
    mounts = []
    for name, cam in cameras.items():
        if not isinstance(cam, Mapping) or set(cam) != _CAMERA_KEYS:
            raise ExtrinsicsError(
                f'camera {name}: keys must be {sorted(_CAMERA_KEYS)}')
        if not isinstance(cam['measured'], bool):
            raise ExtrinsicsError(f'camera {name}: measured must be a boolean')
        for key in ('frame', 'optical_frame', 'source'):
            if not isinstance(cam[key], str) or not cam[key]:
                raise ExtrinsicsError(f'camera {name}: {key} must be a string')
        if cam['measured']:
            xyz = _triple(cam['xyz'], f'camera {name}: xyz')
            rpy = _triple(cam['rpy_deg'], f'camera {name}: rpy_deg')
        else:
            xyz, rpy = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        mounts.append(CameraMount(str(name), cam['frame'],
                                  cam['optical_frame'], cam['measured'],
                                  cam['source'], xyz, rpy))
    return parent, mounts


def load(path: str) -> Tuple[str, List[CameraMount]]:
    """Read and validate an extrinsics file."""
    try:
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
    except OSError as e:
        raise ExtrinsicsError(f'cannot read {path}: {e}') from e
    except yaml.YAMLError as e:
        raise ExtrinsicsError(f'invalid YAML in {path}: {e}') from e
    return parse(data)


def static_frames(parent: str,
                  mounts: List[CameraMount]) -> List[StaticFrame]:
    """Return the transforms to publish: two per measured camera, none otherwise."""
    optical_q = matrix_quaternion(OPTICAL_IN_MOUNT)
    frames = []
    for m in mounts:
        if not m.measured:
            continue
        frames.append(StaticFrame(parent, m.frame, m.xyz,
                                  matrix_quaternion(m.mount_matrix())))
        frames.append(StaticFrame(m.frame, m.optical_frame, (0.0, 0.0, 0.0),
                                  optical_q))
    return frames


def update_mount_text(text: str, name: str, xyz: Tuple[float, float, float],
                      rpy_deg: Tuple[float, float, float],
                      source: str) -> str:
    """
    Return extrinsics YAML text with one camera's mount replaced.

    Sets measured, source, xyz and rpy_deg of camera `name` by editing those
    lines only, so the file's comments survive. The result is validated.
    """
    lines = text.splitlines(keepends=True)
    start = next((i for i, ln in enumerate(lines)
                  if ln.rstrip() == f'  {name}:'), None)
    if start is None:
        raise ExtrinsicsError(f'camera {name} not found')
    values = {
        'measured': 'true',
        'source': yaml.safe_dump(source, default_style='"').strip(),
        'xyz': '[' + ', '.join(f'{v:.4f}' for v in xyz) + ']',
        'rpy_deg': '[' + ', '.join(f'{v:.2f}' for v in rpy_deg) + ']',
    }
    done = set()
    for i in range(start + 1, len(lines)):
        stripped = lines[i].strip()
        if lines[i].startswith('  ') and not lines[i].startswith('    ') \
                and stripped and not stripped.startswith('#'):
            break                     # next camera
        key = stripped.split(':', 1)[0]
        if lines[i].startswith('    ') and key in values:
            lines[i] = f'    {key}: {values[key]}\n'
            done.add(key)
    if done != set(values):
        raise ExtrinsicsError(f'camera {name}: missing '
                              f'{sorted(set(values) - done)}')
    out = ''.join(lines)
    parse(yaml.safe_load(out))
    return out
