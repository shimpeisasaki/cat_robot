"""Inspect launch actions only. Never execute a launch or start hardware."""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


def load(name):
    package = (Path(__file__).parents[2] / 'cat_bringup' if name == 'bringup'
               else Path(__file__).parents[1])
    path = package / 'launch' / (name + '.launch.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(**values):
    result = LaunchContext()
    result.launch_configurations.update(values)
    return result


@pytest.mark.parametrize('entry', ['mapping', 'navigation'])
@pytest.mark.parametrize('mode', ['off', 'standalone', 'rtk'])
def test_gnss_mode_and_custom_inputs_reach_bringup(entry, mode):
    description = load(entry).generate_launch_description()
    ctx = context(gnss_mode=mode, rtk_source='matsudo', gnss_serial='test_serial',
                  serial_port='/dev/test_scan', rplidar_mount='custom',
                  base_motor='ddsm115', cybergear_config='/tmp/CAT profile.yaml',
                  rplidar_roll='.25', rplidar_yaw='.75')
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    include = next(action for action in description.entities
                   if isinstance(action, IncludeLaunchDescription)
                   and 'gnss_mode' in dict(action.launch_arguments))
    forwarded = {key: perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
                 for key, value in include.launch_arguments}
    assert forwarded['base_motor'] == 'ddsm115'
    assert forwarded['cybergear_config'] == '/tmp/CAT profile.yaml'
    assert forwarded['gnss_mode'] == mode
    assert forwarded['rtk_source'] == 'matsudo'
    assert forwarded['gnss_serial'] == 'test_serial'
    assert forwarded['serial_port'] == '/dev/test_scan'
    assert forwarded['rplidar_mount'] == 'custom'
    assert forwarded['rplidar_roll'] == '.25' and forwarded['rplidar_yaw'] == '.75'


@pytest.mark.parametrize('entry', ['bringup', 'mapping', 'navigation'])
def test_only_current_gnss_and_mount_entrances_are_declared(entry):
    declarations = {action.name: action for action in load(entry).generate_launch_description().entities
                    if isinstance(action, DeclareLaunchArgument)}
    assert 'use_gnss' not in declarations
    assert declarations['rplidar_mount'].choices == ['front', 'custom']
    ctx = context()
    for action in declarations.values():
        action.execute(ctx)
    assert ctx.launch_configurations['gnss_mode'] == 'off'
    assert ctx.launch_configurations['odom_source'] == 'lio'
    assert ctx.launch_configurations['use_zed'] == 'false'
    if entry == 'navigation':
        assert 'localization_map' in declarations


@pytest.mark.parametrize('mode,enabled,filename', [
    ('off', False, 'gnss_launch_compatible.launch.py'),
    ('standalone', True, 'gnss_launch_compatible.launch.py'),
    ('rtk', True, 'gnss_rtk.launch.py'),
])
def test_bringup_selects_gnss_receiver_and_forwards_correction_inputs(mode, enabled, filename):
    description = load('bringup').generate_launch_description()
    ctx = context(gnss_mode=mode, rtk_source='matsudo', gnss_serial='test_receiver')
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    include = next(action for action in description.entities
                   if isinstance(action, IncludeLaunchDescription)
                   and 'device_serial_string' in dict(action.launch_arguments))
    assert include.condition.evaluate(ctx) == enabled
    # Both receiver files only construct actions; never execute their containers
    # or RTK OpaqueFunction. location is expanded by this public loading API.
    include.launch_description_source.get_launch_description(ctx)
    assert Path(include.launch_description_source.location).name == filename
    forwarded = {key: perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
                 for key, value in include.launch_arguments}
    assert forwarded == {'rtk_source': 'matsudo', 'frame_id': 'gnss_antenna_link',
                         'device_serial_string': 'test_receiver'}


@pytest.mark.parametrize('mount,expected', [('front', '0'), ('custom', '.25')])
def test_mount_keeps_front_geometry_and_custom_override(mount, expected):
    module = load('bringup')
    value = module.rplidar_mount_value('rplidar_roll', '0')
    assert value.perform(context(rplidar_mount=mount, rplidar_roll='.25')) == expected


def declared_context(module, **values):
    ctx = context(**values)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(ctx)
    return ctx


@pytest.mark.parametrize('options,package,executable', [
    ({}, 'gnss_emcl2', 'gnss_emcl2'),
    ({'localization_backend': 'emcl2'}, 'emcl2', 'emcl2_node'),
])
def test_saved_map_backend_without_gnss(monkeypatch, tmp_path, options, package, executable):
    path = tmp_path / 'map.yaml'
    path.write_text('{}')
    parent = load('navigation')
    ctx = declared_context(parent, localization_map=str(path), navigation_map='', **options)
    include = parent.map_nodes(ctx)[-1]
    forwarded = {key: perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
                 for key, value in include.launch_arguments}
    assert forwarded['localization_backend'] == package
    assert forwarded['use_gnss_reset'] == forwarded['use_gnss_fusion'] == 'false'
    module = load('localization')
    defaults = declared_context(module, map=str(path)).launch_configurations
    assert defaults['localization_backend'] == 'gnss_emcl2'
    assert defaults['use_gnss_reset'] == defaults['use_gnss_fusion'] == 'false'
    child = declared_context(module, **forwarded)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    node, = module.localization_nodes(child)
    assert (node['package'], node['executable'], node['name']) == (package, executable, 'emcl2')
    assert node['remappings'] == [('map', '/localization/map')]
    params = node['parameters'][-1]
    assert params['use_gnss_reset'].evaluate(child) is False
    assert ('use_gnss_fusion' in params) == (package == 'gnss_emcl2')
    assert not params.get('use_gnss_fusion')


@pytest.mark.parametrize('reset,fusion', [('true', 'false'), ('false', 'true'), ('true', 'true')])
def test_gnss_options_share_one_converter(tmp_path, reset, fusion, monkeypatch):
    module = load('localization')
    ctx = declared_context(module, map='map.yaml', use_gnss_reset=reset, use_gnss_fusion=fusion)
    with pytest.raises(RuntimeError, match='gnss_map_params_file'):
        module.localization_nodes(ctx)
    path = tmp_path / 'calibration.yaml'
    path.write_text('/**: {ros__parameters: {}}')
    parent = load('navigation')
    parent_ctx = declared_context(parent, localization_map=str(path), navigation_map='',
                                  use_gnss_reset=reset, use_gnss_fusion=fusion)
    with pytest.raises(ValueError, match='gnss_map_params_file'):
        parent.map_nodes(parent_ctx)
    parent_ctx.launch_configurations['gnss_map_params_file'] = str(path)
    include = parent.map_nodes(parent_ctx)[-1]
    forwarded = {key: perform_substitutions(parent_ctx, normalize_to_list_of_substitutions(value))
                 for key, value in include.launch_arguments}
    ctx = declared_context(module, **forwarded)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    converter, node = module.localization_nodes(ctx)
    assert converter['package'] == 'gnss2map'
    assert converter['parameters'][0] == str(path)
    params = node['parameters'][-1]
    assert params['use_gnss_reset'].evaluate(ctx) == (reset == 'true')
    assert params['use_gnss_fusion'] == (fusion == 'true')


@pytest.mark.parametrize('option', ['use_gnss_reset', 'use_gnss_fusion'])
def test_navigation_rejects_slam_before_creating_nodes(option):
    module = load('navigation')
    with pytest.raises(ValueError, match='saved-map'):
        module.map_nodes(declared_context(module, slam='true', **{option: 'true'}))


@pytest.mark.parametrize('entry', ['navigation', 'localization'])
def test_legacy_backend_rejects_fusion(entry):
    module = load(entry)
    ctx = declared_context(module, map='map.yaml', localization_backend='emcl2', use_gnss_fusion='true')
    with pytest.raises(ValueError, match='gnss_emcl2'):
        (module.map_nodes if entry == 'navigation' else module.localization_nodes)(ctx)


def test_cyber_cat_footprint_matches_urdf_and_collision_monitor():
    repository = Path(__file__).resolve().parents[2]
    nav = yaml.safe_load((repository / 'cat_navigation/config/nav2_params.yaml').read_text())
    body = [[0.19, 0.175], [0.19, -0.175], [-0.45, -0.175], [-0.45, 0.175]]
    for costmap in ('local_costmap', 'global_costmap'):
        params = nav[costmap][costmap]['ros__parameters']
        assert yaml.safe_load(params['footprint']) == body
        assert params['footprint_padding'] == .01
    model = ET.parse(repository / 'cat_bringup/urdf/experiment_robot.urdf.xacro')
    visual = model.find('./link[@name="safety_footprint_link"]/visual')
    center = float(visual.find('origin').attrib['xyz'].split()[0])
    length, width, _ = map(float, visual.find('geometry/box').attrib['size'].split())
    assert (center + length / 2, center - length / 2, width / 2) == pytest.approx(
        (body[0][0], body[-1][0], body[0][1]))
    collision = nav['collision_monitor']['ros__parameters']
    assert collision['FrontStop']['points'] == pytest.approx(
        [.44, .19, .44, -.19, .165, -.19, .165, .19])
    assert collision['FootprintApproach']['footprint_topic'] == '/local_costmap/published_footprint'


@pytest.mark.parametrize('mode', ['planar', 'spatial'])
def test_navigation_forwards_lio_and_keeps_front_scan(mode):
    module = load('navigation')
    ctx = declared_context(module, odom_source='lio', odom_pose_mode=mode)
    action = next(a for a in module.generate_launch_description().entities
                  if isinstance(a, IncludeLaunchDescription)
                  and 'odom_source' in dict(a.launch_arguments))
    args = {key: perform_substitutions(ctx, normalize_to_list_of_substitutions(value))
            for key, value in action.launch_arguments}
    assert args['odom_source'] == 'lio' and args['odom_pose_mode'] == mode
    assert args['use_zed'] == 'false' and args['require_navigation'] == 'true'
    assert args['lidar_source'] == 'rplidar' and args['rplidar_mount'] == 'front'


@pytest.mark.parametrize('entry', ['bringup', 'mapping', 'navigation'])
@pytest.mark.parametrize('source,profile', [('wheel', 'zed_sensors.yaml'), ('vio', 'zed_vio.yaml')])
def test_zed_sources_enable_required_profile_without_extra_flags(entry, source, profile):
    module = load(entry)
    ctx = declared_context(module, odom_source=source)
    assert ctx.launch_configurations['use_zed'] == 'true'
    assert Path(ctx.launch_configurations['zed_config']).name == profile
    if entry != 'bringup':
        action, = [a for a in module.generate_launch_description().entities
                   if isinstance(a, IncludeLaunchDescription)
                   and 'odom_source' in dict(a.launch_arguments)]
        args = dict(action.launch_arguments)
        assert args['odom_source'].perform(ctx) == source
        assert args['use_zed'].perform(ctx) == 'true'
        assert Path(args['zed_config'].perform(ctx)).name == profile
