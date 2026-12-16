"""Standalone Livox Horizon point cloud and IMU, independent of the base."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    values = context.launch_configurations
    if values['timestamp_mode'] not in ('sensor', 'host_offset'):
        raise ValueError('timestamp_mode must be sensor or host_offset')
    share = FindPackageShare('cat_bringup')
    parameters = {
        'user_config_path': LaunchConfiguration('user_config'),
        'timestamp_mode': values['timestamp_mode'],
        'publish_point_time': ParameterValue(LaunchConfiguration('publish_point_time'), value_type=bool),
        'imu_acceleration_unit': 'm_s2',
        'imu_calibration_enabled': ParameterValue(
            LaunchConfiguration('apply_imu_calibration'), value_type=bool),
    }
    enable_imu = values.get('enable_imu', '')
    if enable_imu not in ('', 'true', 'false'):
        raise ValueError('enable_imu must be true or false')
    if enable_imu:
        parameters['enable_imu'] = enable_imu == 'true'
    nodes = [
        Node(
            package='livox_ros2_driver', executable='livox_ros2_driver_node',
            name='horizon_driver', output='screen',
            sigterm_timeout='8',
            parameters=[LaunchConfiguration('config'), LaunchConfiguration('imu_calibration'), parameters]),
        Node(
            package='rviz2', executable='rviz2', name='horizon_rviz', output='screen',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'horizon.rviz'])],
            condition=IfCondition(LaunchConfiguration('show_rviz'))),
    ]
    return nodes


def generate_launch_description():
    share = FindPackageShare('cat_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            share, 'config', 'horizon.yaml'])),
        DeclareLaunchArgument('user_config', default_value=PathJoinSubstitution([
            share, 'config', 'horizon.json'])),
        DeclareLaunchArgument('show_rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('timestamp_mode', default_value='sensor',
                              choices=['sensor', 'host_offset']),
        DeclareLaunchArgument('publish_point_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('imu_calibration', default_value=PathJoinSubstitution([
            FindPackageShare('livox_ros2_driver'), 'config', 'horizon_imu_3WEDH7600100051.yaml'])),
        DeclareLaunchArgument('enable_imu', default_value='', choices=['', 'true', 'false'],
                              description='Override enable_imu in config; empty uses config (default false)'),
        DeclareLaunchArgument('apply_imu_calibration', default_value='true',
                              choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
