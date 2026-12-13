"""Saved-map localization only; requires scan and odom/base/RPLIDAR TF externally."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def gnss_transform(context):
    reset = LaunchConfiguration('use_gnss_reset').perform(context) == 'true'
    fusion = LaunchConfiguration('use_gnss_fusion').perform(context) == 'true'
    if not (reset or fusion):
        return []
    calibration = Path(LaunchConfiguration('gnss_map_params_file').perform(context)).expanduser()
    if not calibration.is_file():
        raise RuntimeError('GNSS localization requires an explicit gnss_map_params_file for the selected map')
    return [Node(package='gnss2map', executable='gauss_kruger_node',
                 parameters=[str(calibration), {
                     'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
                 output='screen')]


def localization_nodes(context):
    backend = LaunchConfiguration('localization_backend').perform(context)
    fusion = LaunchConfiguration('use_gnss_fusion').perform(context) == 'true'
    if backend == 'emcl2' and fusion:
        raise ValueError('GNSS fusion requires localization_backend:=gnss_emcl2')
    actions = gnss_transform(context)
    parameters = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'use_gnss_reset': ParameterValue(LaunchConfiguration('use_gnss_reset'), value_type=bool),
        'gnss_antenna_frame': 'gnss_antenna_link',
    }
    if backend == 'gnss_emcl2':
        parameters['use_gnss_fusion'] = fusion
    executable = 'gnss_emcl2' if backend == 'gnss_emcl2' else 'emcl2_node'
    # Keep the existing node name so saved emcl2 parameter YAMLs still apply.
    actions.append(Node(
        package=backend, executable=executable, name='emcl2',
        parameters=[LaunchConfiguration('localization_params_file'), parameters],
        remappings=[('map', '/localization/map')], output='screen'))
    return actions


def generate_launch_description():
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to saved map YAML'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('localization_backend', default_value='gnss_emcl2',
                              choices=['gnss_emcl2', 'emcl2']),
        DeclareLaunchArgument('use_gnss_fusion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_gnss_reset', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gnss_map_params_file', default_value=''),
        DeclareLaunchArgument('localization_params_file', default_value=PathJoinSubstitution([
            FindPackageShare('cat_navigation'), 'config', 'emcl2.yaml'])),
        OpaqueFunction(function=localization_nodes),
        Node(package='nav2_map_server', executable='map_server', name='localization_map_server',
             parameters=[clock, {'yaml_filename': LaunchConfiguration('map')}],
             remappings=[('map', '/localization/map')], output='screen'),
        # Only map_server needs lifecycle activation.
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[clock, {'autostart': True, 'node_names': ['localization_map_server']}],
             output='screen'),
    ])
