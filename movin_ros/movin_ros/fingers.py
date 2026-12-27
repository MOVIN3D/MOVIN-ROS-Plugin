"""Complete omitted finger chains for TF and RViz using the Studio actor rest pose."""

from __future__ import annotations

import functools
import math

from movin_ros.convert import Edge
from movin_sdk_python.utils.skeleton_fitting import _reference_offsets
from movin_sdk_python.utils.skeleton_presets import get_preset

# Studio's V3 Puppet and V4 actors share these local Y rotations (right-handed,
# Y-up, degrees). The second thumb joints are asymmetric. Offsets differ by rig.
_REST_Y_DEG = {
    'RightHandThumb1': 60.4, 'RightHandThumb2': -20.4,
    'RightHandIndex1': 5.0, 'RightHandMiddle1': -10.0,
    'RightHandRing1': -15.0, 'RightHandPinky1': -35.0,
    'LeftHandThumb1': -60.4, 'LeftHandThumb2': 20.5,
    'LeftHandIndex1': -5.0, 'LeftHandMiddle1': 10.0,
    'LeftHandRing1': 15.0, 'LeftHandPinky1': 35.0,
}


@functools.lru_cache(maxsize=2)
def _finger_edges(preset):
    skeleton = get_preset(preset)
    offsets = _reference_offsets(skeleton.mjcf_path)
    fingers = []
    for index, name in enumerate(skeleton.body_names):
        if 'Hand' not in name or not name[-1].isdigit():
            continue
        parent, translation = offsets[name]
        half_angle = math.radians(_REST_Y_DEG.get(name, 0.0)) / 2
        rotation = (0.0, math.sin(half_angle), 0.0, math.cos(half_angle))
        # Negative marker ids stay distinct from Studio's nonnegative bone indices.
        fingers.append(Edge(-index, name, parent, translation, rotation))
    return tuple(fingers)


def add_missing_fingers(edges: list, preset: str, v3_studio_fingers: bool) -> None:
    """Append rest edges under available hands, preserving received local transforms."""
    if preset != 'movinman_v4' and not (preset == 'movinman_v3' and v3_studio_fingers):
        return
    indices = {edge.name: i for i, edge in enumerate(edges)}
    added = set()
    for rest in _finger_edges(preset):
        if rest.parent_name not in indices:
            continue
        if rest.name not in indices:
            indices[rest.name] = len(edges)
            edges.append(rest)
            added.add(rest.name)
        elif rest.parent_name in added:
            # A received tip can refer to an omitted parent. Reconnect it once
            # that parent is present, keeping its streamed translation and q.
            i = indices[rest.name]
            if edges[i].parent_name is None:
                edges[i] = edges[i]._replace(parent_name=rest.parent_name)
