"""Inspect the installed entry point only. Never execute a launch action."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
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
    assert ''.join(s.perform(context) for s in declarations['publish_point_time'].default_value) == 'false'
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


def installed(name):
    source = Path(get_package_share_directory('cat_bringup')) / 'launch' / (name + '.launch.py')
    spec = importlib.util.spec_from_file_location(name, source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def declared(module, **options):
    context = LaunchContext()
    context.launch_configurations.update(options)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


def test_parent_bringup_uses_driver_owned_profile():
    module = installed('bringup')
    driver, = module.horizon_nodes(declared(module, lidar_source='horizon', odom_source='wheel'))
    args = dict(driver.launch_arguments)
    expected = Path(get_package_share_directory('livox_ros2_driver'))/'config/horizon_imu_3WEDH7600100051.yaml'
    assert Path(args['imu_calibration']) == expected and expected.is_file()
    assert args['enable_imu'] == '' and 'publish_point_time' not in args


@pytest.fixture
def lio_overlay(monkeypatch, tmp_path):
    module = installed('bringup')
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    monkeypatch.setattr(module, 'get_package_prefix', lambda name: str(tmp_path))
    for package, binary in [('fast_lio', 'fastlio_mapping'), ('livox_ros2_driver', 'livox_ros2_driver_node')]:
        path = tmp_path / 'lib' / package / binary
        path.parent.mkdir(parents=True)
        path.touch(mode=0o755)
        (tmp_path / 'share' / package / 'config').mkdir(parents=True)
    driver = tmp_path / 'share/livox_ros2_driver/config'
    (driver / 'horizon_point_time.yaml').touch()
    (driver / 'horizon_imu_3WEDH7600100051.yaml').touch()
    (tmp_path / 'share/fast_lio/config/horizon.yaml').write_text(
        '/**:\n  ros__parameters:\n    mapping: {extrinsic_est_en: false}\n'
        '    common: {lid_topic: /livox/lidar, imu_topic: /livox/imu}\n')
    return module


@pytest.mark.parametrize('lidar', ['rplidar', 'horizon'])
def test_lio_selects_one_timed_horizon_and_one_mapper(lio_overlay, monkeypatch, lidar, tmp_path):
    module = lio_overlay
    context = declared(module, lidar_source=lidar)
    assert context.launch_configurations['odom_source'] == 'lio'
    assert context.launch_configurations['use_zed'] == 'false'
    actions = module.generate_launch_description().entities
    assert isinstance(next(a for a in actions if not isinstance(a, DeclareLaunchArgument)), OpaqueFunction)
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    scan, = [a for a in includes if 'filter_config' in dict(a.launch_arguments)]
    assert scan.condition.evaluate(context) == (lidar == 'rplidar')
    assert not next(a for a in includes if 'zed_config' in dict(a.launch_arguments)).condition.evaluate(context)
    horizon, mapper = module.horizon_nodes(context)
    assert mapper['package'] == 'fast_lio' and mapper['executable'] == 'fastlio_mapping'
    assert mapper['parameters'] == [str(tmp_path / 'share/fast_lio/config/horizon.yaml')]
    assert not mapper.get('respawn')
    child = installed('horizon')
    monkeypatch.setattr(child, 'Node', lambda **kwargs: kwargs)
    ctx = declared(child, **dict(horizon.launch_arguments))
    driver, rviz = child.setup(ctx)
    assert not rviz['condition'].evaluate(ctx)
    params = driver['parameters'][-1]
    assert params['enable_imu'] and params['imu_calibration_enabled'].evaluate(ctx)
    assert params['publish_point_time'].evaluate(ctx) is True
    assert params['imu_acceleration_unit'] == 'm_s2' and params['timestamp_mode'] == 'host_offset'

    odom = installed('odometry')
    ctx = declared(odom)
    assert ctx.launch_configurations['odom_source'] == 'lio'
    ekf, = [a for a in odom.generate_launch_description().entities if isinstance(a, IncludeLaunchDescription)]
    assert not ekf.condition.evaluate(ctx)


def test_lio_checks_dependencies_only_when_active(lio_overlay, monkeypatch):
    def missing(name):
        raise PackageNotFoundError(name)
    module = lio_overlay
    monkeypatch.setattr(module, 'get_package_prefix', missing)
    for source in ('vio', 'wheel'):
        assert not module.horizon_nodes(declared(module, odom_source=source))
    sensors = declared(module, use_base='false')
    assert sensors.launch_configurations['use_zed'] == 'true'
    assert not module.horizon_nodes(sensors)
    with pytest.raises(ValueError, match='use_lidar'):
        module.horizon_nodes(declared(module, odom_source='lio', use_lidar='false'))
    with pytest.raises(RuntimeError, match='livox_ros2_driver'):
        module.horizon_nodes(declared(module, odom_source='lio'))


@pytest.mark.parametrize('missing,reason', [
    ('lib/fast_lio/fastlio_mapping', 'fastlio_mapping'),
    ('share/fast_lio/config/horizon.yaml', 'horizon.yaml'),
    ('share/livox_ros2_driver/config/horizon_point_time.yaml', 'publish_point_time'),
    ('share/livox_ros2_driver/config/horizon_imu_3WEDH7600100051.yaml', 'calibration'),
])
def test_lio_rejects_incompatible_overlay(lio_overlay, tmp_path, missing, reason):
    path = tmp_path / missing
    if missing.endswith('/horizon.yaml'):
        path.write_text('/**: {ros__parameters: {mapping: {extrinsic_est_en: true}}}')
    else:
        path.unlink()
    with pytest.raises(RuntimeError, match=reason):
        lio_overlay.horizon_nodes(declared(lio_overlay, odom_source='lio'))


@pytest.mark.parametrize('source', ['lio', 'vio', 'wheel'])
def test_wheel_ekf_is_exclusive_and_never_owns_navigation_tf(source):
    module = installed('odometry')
    context = declared(module, odom_source=source)
    ekf, = [a for a in module.generate_launch_description().entities
            if isinstance(a, IncludeLaunchDescription)]
    assert ekf.condition.evaluate(context) == (source == 'wheel')
    assert dict(ekf.launch_arguments) == {
        'ekf_output': '/wheel_odom', 'ekf_frame': 'wheel_odom', 'ekf_publish_tf': 'false'}
