"""P0 gate: internal interface fields match SPEC_PERCEPTION.md section 4."""

import importlib

from lite3_perception_interfaces.msg import (
    LocatedDetection, LocatedDetectionArray, QrDecode, SceneRequest,
    SceneResult, TaskStatus, TaskSubmission)
import pytest

EXPECTED = {
    LocatedDetection: {
        'header': 'std_msgs/Header',
        'camera': 'string',
        'class_name': 'string',
        'score': 'float',
        'bbox': 'vision_msgs/BoundingBox2D',
        'has_position': 'boolean',
        'position': 'geometry_msgs/Point',
        'camera_position': 'geometry_msgs/Point',
        'range_m': 'float',
        'top_height_m': 'float',
        'has_floor_position': 'boolean',
        'floor_position': 'geometry_msgs/Point',
        'floor_yaw': 'float',
        'valid': 'boolean',
        'reject_reason': 'string',
    },
    LocatedDetectionArray: {
        'header': 'std_msgs/Header',
        'detections': 'sequence<lite3_perception_interfaces/LocatedDetection>',
    },
    QrDecode: {
        'header': 'std_msgs/Header',
        'camera': 'string',
        'text': 'string',
        'bbox': 'vision_msgs/BoundingBox2D',
    },
    SceneRequest: {
        'header': 'std_msgs/Header',
        'request_id': 'uint32',
        'cell_x': 'int32',
        'cell_y': 'int32',
        'cameras': 'sequence<string>',
        'image': 'sensor_msgs/CompressedImage',
    },
    SceneResult: {
        'header': 'std_msgs/Header',
        'request_id': 'uint32',
        'backend': 'string',
        'cell_x': 'int32',
        'cell_y': 'int32',
        'success': 'boolean',
        'error': 'string',
        'scene_type': 'string',
        'object_labels': 'sequence<string>',
        'hazard_labels': 'sequence<string>',
        'printed_person_visible': 'boolean',
        'qr_visible': 'boolean',
        'confidence': 'float',
        'evidence': 'string',
        'latency_s': 'float',
        'raw_json': 'string',
    },
    TaskSubmission: {
        'header': 'std_msgs/Header',
        'task_id': 'string',
        'task_type': 'string',
        'scene_type': 'string',
        'label': 'string',
        'has_pos': 'boolean',
        'pos_x': 'float',
        'pos_y': 'float',
        'message': 'string',
        'score': 'float',
        'provisional': 'boolean',
    },
    TaskStatus: {
        'header': 'std_msgs/Header',
        'task_id': 'string',
        'status': 'uint8',
        'detail': 'string',
        'attempts': 'uint32',
        'payload_json': 'string',
    },
}


@pytest.mark.parametrize('msg_type', list(EXPECTED), ids=lambda t: t.__name__)
def test_fields_match_spec(msg_type):
    """Field names, order and types match the spec exactly."""
    fields = msg_type.get_fields_and_field_types()
    assert list(fields.items()) == list(EXPECTED[msg_type].items())


def test_scene_query_action_removed():
    """The SceneQuery action was replaced by SceneRequest/SceneResult."""
    with pytest.raises(ImportError):
        importlib.import_module('lite3_perception_interfaces.action')
