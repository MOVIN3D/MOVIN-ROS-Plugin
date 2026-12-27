"""Regression tests for Studio finger rest poses on the shared V3/V4 layout."""

import math
import xml.etree.ElementTree as ET

from movin_ros import convert, fingers, frame_source
from movin_sdk_python.utils.skeleton_presets import get_preset

import pytest


def _body_only(frame):
    return [b for b in frame['bones']
            if not ('Hand' in b['bone_name'] and b['bone_name'][-1].isdigit())]


def test_auto_and_v3_defaults(live_frames, legacy_frames):
    """Keep auto on V3 and preserve incomplete hands unless opted in."""
    frame = live_frames[0]
    bones = _body_only(frame)
    assert len(bones) == 25
    for sample in (frame, dict(frame, bones=bones)):
        assert frame_source.detect_preset(sample) == 'movinman_v3'
    edges = convert.local_edges(bones)
    fingers.add_missing_fingers(edges, 'movinman_v3', False)
    assert edges == convert.local_edges(bones)
    fingers.add_missing_fingers(edges, 'movinman_v3', True)
    assert len(edges) == 55
    thumb = next(e for e in edges if e.name == 'RightHandThumb1')
    assert thumb.q_xyzw[1] == pytest.approx(math.sin(math.radians(60.4) / 2))
    legacy = _body_only(legacy_frames[0])
    edges = convert.local_edges(legacy)
    fingers.add_missing_fingers(edges, 'movinman', True)
    assert edges == convert.local_edges(legacy)


def test_v4_studio_rest(live_frames):
    """Match the SDK V4 keyframe in ROS local axes for all 30 missing joints."""
    preset = get_preset('movinman_v4')
    key = ET.parse(preset.mjcf_path).find("./keyframe/key[@name='studio_rest']")
    qpos = list(map(float, key.get('qpos').split()))
    bones = _body_only(live_frames[0])
    edges = convert.local_edges(bones)
    fingers.add_missing_fingers(edges, 'movinman_v4', False)
    assert len(edges) == len({e.bone_index for e in edges}) == 55
    assert edges[:25] == convert.local_edges(bones)
    by_name = {e.name: e for e in edges}
    assert set(by_name) == set(preset.body_names) | {'RootBone'}
    assert by_name['RightHandThumb1'].t_xyz == pytest.approx((-0.041726, -0.020077, 0.027704))
    for edge in edges[25:]:
        assert edge.parent_name in by_name
        assert edge.bone_index < 0
        start = 7 + 3 * preset.joint_bones.index(edge.name)
        x, y, z = qpos[start:start + 3]
        assert (x, y) == pytest.approx((0, 0), abs=1e-6)
        expected = (0, math.sin(z / 2), 0, math.cos(z / 2))
        assert edge.q_xyzw == pytest.approx(expected, abs=1e-6)


@pytest.mark.parametrize('preset', ['movinman_v3', 'movinman_v4'])
def test_streamed_fingers_win(live_frames, preset):
    """Keep received local poses even when the parent finger joint was omitted."""
    bones = live_frames[0]['bones']
    edges = convert.local_edges(bones)
    fingers.add_missing_fingers(edges, preset, True)
    assert edges == convert.local_edges(bones)
    tip = next(e for e in edges if e.name == 'RightHandThumb3')
    partial = [b for b in bones if b['bone_name'] not in ('RightHandThumb2', 'LeftHand')]
    edges = convert.local_edges(partial)
    fingers.add_missing_fingers(edges, preset, True)
    assert tip in edges
    assert len(edges) == 54
    edges = convert.local_edges([b for b in _body_only(live_frames[0])
                                 if b['bone_name'] != 'LeftHand'])
    fingers.add_missing_fingers(edges, preset, True)
    assert not any(e.name.startswith('LeftHand') for e in edges)


@pytest.mark.parametrize('preset,opt_in,count', [
    ('auto', False, 25), ('auto', True, 55), ('movinman_v4', False, 55),
])
def test_frame_sink_hand_toggle(live_frames, preset, opt_in, count):
    """Switch finger streaming on and off without adding synthetic bones to MocapFrame."""
    pytest.importorskip('rclpy')
    from unittest.mock import Mock

    from builtin_interfaces.msg import Time
    from movin_ros.mocap_node import FramePublisherSink

    node = Mock(preset=preset, v3_studio_fingers=opt_in, publish_frame=True,
                publish_tf=True, publish_markers=True, actor_filter='', tf_prefix='movin',
                world_frame='world', forward_mode='isaac_world', skeleton_offset=(0., 0., 0.),
                max_frames=0)
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    sink = FramePublisherSink(node)
    for frame, enabled in zip(live_frames, [False, True, False]):
        bones = frame['bones'] if enabled else _body_only(frame)
        sink.on_frame(dict(frame, bones=bones))
        msg = node.frame_pub.publish.call_args.args[0]
        assert msg.preset == ('movinman_v3' if preset == 'auto' else preset)
        assert len(msg.bones) == (55 if enabled else 25)
        transforms = node.tf_broadcaster.sendTransform.call_args.args[0]
        markers = node.marker_pub.publish.call_args.args[0].markers
        joints = [m for m in markers if m.ns.endswith('/joints') and m.action == m.ADD]
        assert len(transforms) == len(joints) == (55 if enabled else count)
        assert sum(m.id < 0 for m in joints) == len(joints) - len(msg.bones)
