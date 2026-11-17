"""
OpenVINO runtime wrapper for an exported YOLO model directory (spec 7).

A model directory holds exactly one .xml (with its .bin) and the
metadata.yaml written by the Ultralytics export (class names, imgsz).
"""

from dataclasses import dataclass
import glob
import os
from typing import Dict

import numpy as np
import yaml


class ModelLoadError(RuntimeError):
    """Raised when a model directory is missing or unusable."""


@dataclass(frozen=True)
class ModelInfo:
    """What the node needs to know about an exported model."""

    model_dir: str
    xml_path: str
    names: Dict[int, str]
    imgsz: int


def resolve_model_dir(model_path: str, models_root: str) -> str:
    """Absolute model directory; a relative path is taken under models_root."""
    if not model_path:
        raise ModelLoadError('model_path is empty')
    path = (model_path if os.path.isabs(model_path)
            else os.path.join(models_root, model_path))
    if not os.path.isdir(path):
        raise ModelLoadError(
            f'model directory {path} not found (export it with '
            'tools/export_detector.py and rebuild; see tools/models.yaml)')
    return path


def load_model_info(model_dir: str) -> ModelInfo:
    """Read the .xml path, class names and input size of a model directory."""
    xmls = sorted(glob.glob(os.path.join(model_dir, '*.xml')))
    if len(xmls) != 1:
        raise ModelLoadError(
            f'{model_dir} must hold exactly one .xml, found {len(xmls)}')
    meta_path = os.path.join(model_dir, 'metadata.yaml')
    try:
        with open(meta_path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)
    except OSError as e:
        raise ModelLoadError(f'cannot read {meta_path}: {e}') from e
    names = meta.get('names') if isinstance(meta, dict) else None
    imgsz = meta.get('imgsz') if isinstance(meta, dict) else None
    if not isinstance(names, dict) or not names:
        raise ModelLoadError(f'{meta_path} has no class names')
    if isinstance(imgsz, int):
        imgsz = [imgsz, imgsz]
    if (not isinstance(imgsz, list) or len(imgsz) != 2
            or imgsz[0] != imgsz[1]):
        raise ModelLoadError(f'{meta_path}: imgsz must be square, got {imgsz}')
    return ModelInfo(model_dir, xmls[0],
                     {int(k): str(v) for k, v in names.items()},
                     int(imgsz[0]))


class OpenVinoDetector:
    """Compiled model with one infer request (not thread-safe)."""

    def __init__(self, info: ModelInfo, device: str, num_threads: int):
        """Read and compile the model; check its input shape."""
        import openvino as ov  # deferred: only the detector needs it

        self.info = info
        core = ov.Core()
        try:
            model = core.read_model(info.xml_path)
        except RuntimeError as e:
            raise ModelLoadError(f'cannot read {info.xml_path}: {e}') from e
        shape = list(model.input(0).get_partial_shape().to_shape())
        expected = [1, 3, info.imgsz, info.imgsz]
        if shape != expected:
            raise ModelLoadError(
                f'model input {shape} does not match {expected}')
        config = {'PERFORMANCE_HINT': 'LATENCY'}
        if num_threads > 0:
            config['INFERENCE_NUM_THREADS'] = int(num_threads)
        try:
            compiled = core.compile_model(model, device, config)
        except RuntimeError as e:
            raise ModelLoadError(
                f"cannot compile for device '{device}': {e}") from e
        self._request = compiled.create_infer_request()

    def infer(self, tensor: np.ndarray) -> np.ndarray:
        """Run one inference; returns a copy of the first output."""
        self._request.infer({0: tensor})
        return self._request.get_output_tensor(0).data.copy()
