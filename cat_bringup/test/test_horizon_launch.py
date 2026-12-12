"""Inspect the installed entry point only. Never execute a launch action."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch import LaunchContext


def test_horizon_has_one_driver_and_sensor_owned_calibration(monkeypatch):
    source = Path(get_package_share_directory('cat_bringup'))/'launch/horizon.launch.py'
    spec = importlib.util.spec_from_file_location('horizon_direct', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    declarations = {a.name: a for a in module.generate_launch_description().entities
                    if isinstance(a, DeclareLaunchArgument)}
    context = LaunchContext()
    profile = ''.join(s.perform(context) for s in declarations['imu_calibration'].default_value)
    assert Path(profile).is_file()
    assert Path(profile).parent == Path(get_package_share_directory('livox_ros2_driver'))/'config'
    for mode in ('sensor', 'host_offset'):
        for enabled in ('true', 'false'):
            # ParameterValue caches evaluation; each launch gets fresh actions.
            nodes = module.setup(SimpleNamespace(launch_configurations={'timestamp_mode': mode}))
            runtime = [n for n in nodes if n['package'] != 'rviz2']
            assert len(runtime) == 1
            assert runtime[0]['package'] == 'livox_ros2_driver'
            assert not runtime[0].get('remappings')
            context.launch_configurations['apply_imu_calibration'] = enabled
            overrides = runtime[0]['parameters'][-1]
            assert overrides['imu_calibration_enabled'].evaluate(context) is (enabled == 'true')
    for enabled in ('', 'true', 'false'):
        nodes = module.setup(SimpleNamespace(launch_configurations={
            'timestamp_mode': 'host_offset', 'enable_imu': enabled}))
        overrides = nodes[0]['parameters'][-1]
        if enabled:
            assert overrides['enable_imu'] is (enabled == 'true')
        else:
            assert 'enable_imu' not in overrides  # YAML remains authoritative.
    import yaml
    share = Path(get_package_share_directory('cat_bringup'))
    assert yaml.safe_load((share/'config/horizon.yaml').read_text())['horizon_driver'][
        'ros__parameters']['enable_imu'] is False
    assert ''.join(s.perform(context) for s in declarations['enable_imu'].default_value) == ''
    prefix = Path(get_package_share_directory('cat_bringup')).parents[1]
    for name in ('horizon_imu', 'horizon_imu_calibrate', 'horizon_time_bridge'):
        assert not (prefix/'lib/cat_bringup'/name).exists()
    assert not (Path(get_package_share_directory('cat_bringup'))/'config/horizon_imu.yaml').exists()


def test_parent_bringup_uses_driver_owned_profile():
    source = Path(get_package_share_directory('cat_bringup'))/'launch/bringup.launch.py'
    spec = importlib.util.spec_from_file_location('bringup_direct_calibration', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    actions = module.generate_launch_description().entities
    argument = next(a for a in actions if isinstance(a, DeclareLaunchArgument) and
                    a.name == 'horizon_imu_calibration')
    profile = ''.join(s.perform(LaunchContext()) for s in argument.default_value)
    expected = Path(get_package_share_directory('livox_ros2_driver'))/'config/horizon_imu_3WEDH7600100051.yaml'
    assert Path(profile) == expected and expected.is_file()
