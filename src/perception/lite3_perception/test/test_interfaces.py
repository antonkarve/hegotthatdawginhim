"""P0 gate: internal interface fields match SPEC_PERCEPTION.md section 4."""

from lite3_perception_interfaces.action import SceneQuery
from lite3_perception_interfaces.msg import (
    LocatedDetection, LocatedDetectionArray, QrDecode)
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
        'facing': 'geometry_msgs/Vector3',
        'range_m': 'float',
        'top_height_m': 'float',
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
    SceneQuery.Goal: {
        'camera': 'string',
        'image': 'sensor_msgs/CompressedImage',
        'task_ids': 'sequence<string>',
        'clue_ids': 'sequence<string>',
        'clue_texts': 'sequence<string>',
    },
    SceneQuery.Result: {
        'success': 'boolean',
        'error': 'string',
        'scene_description': 'string',
        'room_type': 'string',
        'relevant_to_mission': 'boolean',
        'relevant_task_ids': 'sequence<string>',
        'evidence': 'sequence<string>',
        'confidence': 'float',
        'hazard_symbol': 'string',
        'printed_person_visible': 'boolean',
        'clue_ids_checked': 'sequence<string>',
        'clue_satisfied': 'sequence<boolean>',
        'clue_evidence': 'sequence<string>',
        'clue_image_position': 'sequence<string>',
        'raw_json': 'string',
    },
    SceneQuery.Feedback: {
        'stage': 'string',
    },
}


@pytest.mark.parametrize('msg_type', list(EXPECTED), ids=lambda t: t.__qualname__)
def test_fields_match_spec(msg_type):
    """Field names, order and types match the spec exactly."""
    fields = msg_type.get_fields_and_field_types()
    assert list(fields.items()) == list(EXPECTED[msg_type].items())
