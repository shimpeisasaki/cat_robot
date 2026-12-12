import math
from pathlib import Path
import runpy

from launch import LaunchContext
from launch_ros.actions import Node
import pytest
from visualization_msgs.msg import Marker
import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def test_rings_and_bearings_are_in_base_link():
    messages = runpy.run_path(str(PACKAGE / 'scripts/rviz_polar_grid'))['polar_grid']().markers
    assert all(marker.header.frame_id == 'base_link' and marker.frame_locked for marker in messages)
    assert len({(marker.ns, marker.id) for marker in messages}) == len(messages)
    rings = [marker for marker in messages if marker.type == Marker.LINE_STRIP]
    assert len(rings) == 10
    for index, ring in enumerate(rings, 1):
        assert ring.points[0] == ring.points[-1]
        assert [math.hypot(p.x, p.y) for p in ring.points] == pytest.approx([index / 2] * len(ring.points))

    rays, = (marker for marker in messages if marker.type == Marker.LINE_LIST)
    assert len(rays.points) == 26
    for start, end, degrees in zip(rays.points[::2], rays.points[1::2], range(-90, 91, 15)):
        assert (start.x, start.y, start.z) == (0.0, 0.0, end.z)
        assert math.hypot(end.x, end.y) == pytest.approx(5.0)
        assert math.degrees(math.atan2(end.y, end.x)) == pytest.approx(degrees)
    labels = [marker.text for marker in messages if marker.type == Marker.TEXT_VIEW_FACING]
    assert {'0.5 m', '5 m', '-90°', '0°', '+90°'} <= set(labels)


def test_bringup_enables_the_overlay_with_rviz_only():
    description = runpy.run_path(str(PACKAGE / 'launch/bringup.launch.py'))['generate_launch_description']()
    overlay, = (entity for entity in description.entities
                if isinstance(entity, Node) and entity.node_executable == 'rviz_polar_grid')
    context = LaunchContext()
    for enabled in (True, False):
        context.launch_configurations['rviz'] = str(enabled).lower()
        assert overlay.condition.evaluate(context) is enabled
    config = yaml.safe_load((PACKAGE / 'rviz/experiment_robot.rviz').read_text())
    display, = (item for item in config['Visualization Manager']['Displays']
                if item.get('Name') == 'Range and bearing')
    assert display['Enabled'] and display['Class'] == 'rviz_default_plugins/MarkerArray'
    assert display['Topic']['Value'] == '/rviz/polar_grid'
    assert display['Topic']['Durability Policy'] == 'Transient Local'
