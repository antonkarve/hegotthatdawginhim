"""P1 G5: side-camera driver settings and launch description (no hardware)."""

import copy
import importlib.util
import os

from launch import LaunchContext
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
import pytest
import yaml

from lite3_perception.core.side_cameras import (
    load_side_cameras, node_specs, SideCameraError)

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(PKG, 'config', 'side_cameras.yaml')
CAMERAS = os.path.join(PKG, 'config', 'cameras.yaml')
LAUNCH = os.path.join(PKG, 'launch', 'side_cameras.launch.py')
SUPERVISOR = os.path.join(PKG, 'config', 'side_camera_supervisor.yaml')


@pytest.fixture
def config():
    return load_side_cameras(CONFIG)


def _cameras_yaml():
    with open(CAMERAS, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)['/**']['ros__parameters']['cameras']


def test_two_nodes_with_expected_namespaces_and_devices(config):
    specs = node_specs(config)
    assert [s.side for s in specs] == ['left', 'right']
    assert [s.namespace for s in specs] == ['/cam_left', '/cam_right']
    assert [s.parameters['video_device'] for s in specs] == \
        ['/dev/camera1', '/dev/camera2']


def test_frames_and_topics_match_cameras_yaml(config):
    cams = _cameras_yaml()
    for spec in node_specs(config):
        cam = cams[spec.side]
        assert spec.parameters['camera_frame_id'] == cam['optical_frame']
        assert cam['image_topic'] == spec.namespace + '/image_raw'
        assert cam['info_topic'] == spec.namespace + '/camera_info'


def test_distinct_package_calibration_urls(config):
    urls = [s.parameters['camera_info_url'] for s in node_specs(config)]
    assert urls[0] != urls[1]
    for side, url in zip(['left', 'right'], urls):
        assert url == ('package://lite3_perception/config/calibration/'
                       f'cam_{side}.yaml')


def test_driver_settings_shared(config):
    left, right = node_specs(config)
    for key in ('pixel_format', 'image_size', 'output_encoding',
                'auto_exposure', 'exposure_time_absolute', 'gain',
                'exposure_dynamic_framerate'):
        assert left.parameters[key] == right.parameters[key]


def test_device_override_swaps_sides(config):
    left, right = node_specs(
        config, {'left': '/dev/camera2', 'right': '/dev/camera1'})
    assert left.parameters['video_device'] == '/dev/camera2'
    assert right.parameters['video_device'] == '/dev/camera1'


def test_empty_override_keeps_config(config):
    left, _ = node_specs(config, {'left': '', 'right': ''})
    assert left.parameters['video_device'] == '/dev/camera1'


@pytest.mark.parametrize('overrides', [
    {'left': '/dev/camera2'},                 # both on camera2
    {'left': '/dev/video0'},                  # not in the container
    {'right': '/dev/v4l/by-id/x'},
    {'middle': '/dev/camera1'},
])
def test_bad_overrides_rejected(config, overrides):
    with pytest.raises(SideCameraError):
        node_specs(config, overrides)


def _mutate(config, fn):
    c = copy.deepcopy(config)
    fn(c)
    return c


@pytest.mark.parametrize('fn', [
    lambda c: c.pop('driver'),
    lambda c: c['cameras'].pop('right'),
    lambda c: c['cameras']['left'].pop('camera_info_url'),
    lambda c: c['cameras']['left'].update(
        camera_info_url=c['cameras']['right']['camera_info_url']),
    lambda c: c['cameras']['left'].update(namespace='/cam_right'),
    lambda c: c['cameras']['left'].update(video_device='/dev/video2'),
    lambda c: c['driver'].update(video_device='/dev/camera1'),
])
def test_invalid_config_rejected(config, fn):
    with pytest.raises(SideCameraError):
        node_specs(_mutate(config, fn))


def _launch_nodes(**configurations):
    spec = importlib.util.spec_from_file_location('side_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ld = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations.update(
        {'config': CONFIG, 'left_device': '', 'right_device': '',
         'supervisor_config': SUPERVISOR, **configurations})
    opaque = [e for e in ld.entities if isinstance(e, OpaqueFunction)]
    assert len(opaque) == 1
    return opaque[0].execute(context)


def test_launch_file_creates_two_v4l2_camera_nodes():
    # Direct launch, without the supervisor (supervise:=false).
    nodes = _launch_nodes(supervise='false')
    assert len(nodes) == 2
    for node in nodes:
        assert isinstance(node, Node)
        assert node.node_package == 'v4l2_camera'
        assert node.node_executable == 'v4l2_camera_node'


def test_launch_file_starts_static_frames_node():
    """The side-camera frames come from perception's node (SPEC 6.3)."""
    spec = importlib.util.spec_from_file_location('side_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ld = module.generate_launch_description()
    nodes = [e for e in ld.entities if isinstance(e, Node)]
    assert len(nodes) == 1
    assert nodes[0].node_package == 'lite3_perception'
    assert nodes[0].node_executable == 'static_frames_node'


def test_launch_file_supervises_drivers_by_default():
    """The default launch runs the drivers under the supervisor (spec 5)."""
    nodes = _launch_nodes(supervise='true', left_device='/dev/camera2',
                          right_device='/dev/camera1')
    assert len(nodes) == 1
    node = nodes[0]
    assert node.node_package == 'lite3_perception'
    assert node.node_executable == 'side_camera_supervisor_node'
    file_param, overrides = node._Node__parameters
    ctx = LaunchContext()
    assert ''.join(s.perform(ctx) for s in file_param.param_file) == \
        SUPERVISOR

    def text(subs):
        return ''.join(s.perform(ctx) for s in subs)
    assert {text(k): yaml.safe_load(text(v))
            for k, v in overrides.items()} == {
        'side_cameras_path': CONFIG, 'left_device': '/dev/camera2',
        'right_device': '/dev/camera1'}


def test_launch_supervise_default_is_true():
    spec = importlib.util.spec_from_file_location('side_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    args = {a.name: a for a in module.generate_launch_description().entities
            if hasattr(a, 'default_value') and hasattr(a, 'name')}
    default = args['supervise'].default_value
    assert ''.join(d.perform(LaunchContext()) for d in default) == 'true'


def test_launch_rejects_bad_supervise_value():
    with pytest.raises(ValueError):
        _launch_nodes(supervise='maybe')


def test_launch_without_drivers_keeps_only_the_frames():
    """drivers:=false (bringup.sh --no-side-cameras): no camera nodes."""
    assert _launch_nodes(supervise='true', drivers='false') == []
    assert len(_launch_nodes(supervise='false', drivers='true')) == 2
    with pytest.raises(ValueError):
        _launch_nodes(supervise='true', drivers='maybe')
