"""Evaluate launch conditions without executing any launch actions."""
import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import yaml


def test_bringup_selects_one_motor_backend(monkeypatch):
    share = Path(get_package_share_directory('cat_bringup'))
    spec = importlib.util.spec_from_file_location(
        'bringup_motor_selection', share / 'launch' / 'bringup.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    entities = module.generate_launch_description().entities
    declarations = {item.name: item for item in entities if isinstance(item, DeclareLaunchArgument)}
    context = LaunchContext()
    for name in ('base_motor', 'use_base', 'cybergear_config', 'robot_config'):
        context.launch_configurations[name] = ''.join(
            part.perform(context) for part in declarations[name].default_value)
    drivers = [item for item in entities if isinstance(item, dict) and item.get('name') == 'base_driver']

    def selected():
        return [node for node in drivers if node['condition'].evaluate(context)]

    [node] = selected()
    assert node['executable'] == 'cybergear_base_driver'
    profile = Path(node['parameters'][0].perform(context))
    assert profile == share / 'config' / 'cybergear.yaml'
    params = yaml.safe_load(profile.read_text())['base_driver']['ros__parameters']
    assert params['allow_drive'] is True
    assert (params['left_motor_id'], params['right_motor_id']) == (1, 2)
    assert (params['left_direction'], params['right_direction']) == (-1, 1)
    assert (params['wheel_base'], params['R_wheel']) == (0.292, 0.075)
    context.launch_configurations['cybergear_config'] = '/tmp/Robot Profile.yaml'
    assert node['parameters'][0].perform(context) == '/tmp/Robot Profile.yaml'

    context.launch_configurations['base_motor'] = 'ddsm115'
    [node] = selected()
    assert node['executable'] == 'base_driver'
    assert node['parameters'][0].perform(context) == str(share / 'config' / 'robot.yaml')

    for backend in ('cybergear', 'ddsm115'):
        context.launch_configurations.update(base_motor=backend, use_base='false')
        assert not selected()
