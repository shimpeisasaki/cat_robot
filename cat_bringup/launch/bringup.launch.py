"""Robot hardware, sensors and command gate; independent of navigation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def rplidar_mount_value(argument, front):
    return PythonExpression([
        "'", front, "' if '", LaunchConfiguration('rplidar_mount'),
        "' == 'front' else '", LaunchConfiguration(argument), "'"])


def generate_launch_description():
    share = FindPackageShare('cat_bringup')
    robot_config = LaunchConfiguration('robot_config')

    def use_motor(backend):
        return IfCondition(PythonExpression([
            "'", LaunchConfiguration('use_base'), "' == 'true' and '",
            LaunchConfiguration('base_motor'), "' == '", backend, "'"]))

    manual_config = LaunchConfiguration('manual_config')
    model = PathJoinSubstitution([share, 'urdf', 'experiment_robot.urdf.xacro'])
    rplidar_roll = rplidar_mount_value('rplidar_roll', '0')
    rplidar_yaw = rplidar_mount_value('rplidar_yaw', '3.141592653589793')
    rplidar_frame = PythonExpression([
        "'RPLIDAR_F' if '", LaunchConfiguration('rplidar_mount'),
        "' == 'front' else 'RPLIDAR_custom'"])
    return LaunchDescription([
        DeclareLaunchArgument('base_motor', default_value='cybergear',
                              choices=['cybergear', 'ddsm115']),
        DeclareLaunchArgument('cybergear_config', default_value=PathJoinSubstitution([
            share, 'config', 'cybergear.yaml'])),
        DeclareLaunchArgument('use_base', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_zed', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('odom_source', default_value='vio', choices=['vio', 'wheel']),
        DeclareLaunchArgument('odom_pose_mode', default_value='planar', choices=['planar', 'spatial']),
        DeclareLaunchArgument('gnss_mode', default_value='off',
            choices=['off', 'standalone', 'rtk'],
            description='GNSS mode; rtk uses the selected correction source (CIT by default)'),
        DeclareLaunchArgument('rtk_source', default_value='cit', choices=['cit', 'matsudo']),
        DeclareLaunchArgument('gnss_serial', default_value=''),
        DeclareLaunchArgument('serial_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('rplidar_mount', default_value='front',
                              choices=['front', 'custom']),
        DeclareLaunchArgument('rplidar_front_blind_rear_angle_deg', default_value='0.0'),
        DeclareLaunchArgument('rplidar_filter_config', default_value=PathJoinSubstitution([
            share, 'config', PythonExpression([
                "'scan_filter.yaml' if '", LaunchConfiguration('rplidar_mount'),
                "' == 'front' else 'scan_filter_custom.yaml'"])])),
        DeclareLaunchArgument('rplidar_x', default_value='0.10019'),
        DeclareLaunchArgument('rplidar_y', default_value='0'),
        DeclareLaunchArgument('rplidar_z', default_value='0.260'),
        DeclareLaunchArgument('rplidar_roll', default_value='0'),
        DeclareLaunchArgument('rplidar_yaw', default_value='3.141592653589793'),
        DeclareLaunchArgument('require_navigation', default_value='false'),
        DeclareLaunchArgument('enable_motor_tools', default_value='false'),
        DeclareLaunchArgument('use_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar_source', default_value='rplidar',
                              choices=['rplidar', 'horizon']),
        DeclareLaunchArgument('horizon_config', default_value=PathJoinSubstitution([
            share, 'config', 'horizon.yaml'])),
        DeclareLaunchArgument('horizon_user_config', default_value=PathJoinSubstitution([
            share, 'config', 'horizon.json'])),
        DeclareLaunchArgument('horizon_enable_imu', default_value='', choices=['', 'true', 'false']),
        DeclareLaunchArgument('horizon_imu_calibration', default_value=PathJoinSubstitution([
            FindPackageShare('livox_ros2_driver'), 'config', 'horizon_imu_3WEDH7600100051.yaml'])),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_joystick', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_panorama', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('panorama_output_dir', default_value='~/ros2_ws/data/d1_vision'),
        DeclareLaunchArgument('serial_number', default_value='10028118'),
        DeclareLaunchArgument('robot_config', default_value=PathJoinSubstitution([
            share, 'config', 'robot.yaml'])),
        DeclareLaunchArgument('manual_config', default_value=PathJoinSubstitution([
            share, 'config', 'manual_control.yaml'])),
        DeclareLaunchArgument('zed_config', default_value=PathJoinSubstitution([
            share, 'config', PythonExpression(["'zed_vio.yaml' if '",
                LaunchConfiguration('odom_source'), "' == 'vio' else 'zed_sensors.yaml'"])])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(
                Command(['xacro ', model, ' use_zed:=', LaunchConfiguration('use_zed'),
                         ' rplidar_mount:=', LaunchConfiguration('rplidar_mount'),
                         ' rplidar_x:=', LaunchConfiguration('rplidar_x'),
                         ' rplidar_y:=', LaunchConfiguration('rplidar_y'),
                         ' rplidar_z:=', LaunchConfiguration('rplidar_z'),
                         ' rplidar_roll:=', LaunchConfiguration('rplidar_roll'),
                         ' rplidar_yaw:=', LaunchConfiguration('rplidar_yaw')]),
                value_type=str)}], output='screen'),
        Node(package='ddsm115_controller', executable='base_driver',
             name='base_driver', parameters=[robot_config, {
                 'require_safety_heartbeat': True,
                 'enable_motor_tools': ParameterValue(LaunchConfiguration('enable_motor_tools'), value_type=bool)}],
             output='screen', respawn=True, respawn_delay=2.0,
             condition=use_motor('ddsm115')),
        Node(package='ddsm115_controller', executable='cybergear_base_driver',
             name='base_driver', parameters=[LaunchConfiguration('cybergear_config')],
             output='screen', respawn=True, respawn_delay=2.0,
             condition=use_motor('cybergear')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                share, 'launch', 'odometry.launch.py'])),
            launch_arguments={'odom_source': LaunchConfiguration('odom_source'),
                              'odom_pose_mode': LaunchConfiguration('odom_pose_mode')}.items(),
            condition=IfCondition(LaunchConfiguration('use_base'))),
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             parameters=[{'autorepeat_rate': 20.0, 'deadzone': 0.05}],
             condition=IfCondition(LaunchConfiguration('enable_joystick'))),
        Node(package='ddsm115_controller', executable='curvature_teleop',
             name='curvature_teleop', parameters=[manual_config], output='screen',
             remappings=[('/cmd_vel_teleop', '/cmd_vel_teleop_raw')],
             condition=IfCondition(LaunchConfiguration('enable_joystick'))),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother_manual', parameters=[manual_config], output='screen',
             remappings=[('cmd_vel', '/cmd_vel_teleop_raw'), ('cmd_vel_smoothed', '/cmd_vel_teleop')],
             condition=IfCondition(LaunchConfiguration('use_base'))),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='manual_velocity_smoother_lifecycle_manager', output='screen',
             parameters=[{'autostart': True, 'node_names': ['velocity_smoother_manual']}],
             condition=IfCondition(LaunchConfiguration('use_base'))),
        Node(package='cat_bringup', executable='base_safety', name='base_safety',
             parameters=[{
                 'enable_joystick': ParameterValue(LaunchConfiguration('enable_joystick'), value_type=bool),
                 'require_navigation': ParameterValue(LaunchConfiguration('require_navigation'), value_type=bool)}],
             output='screen', condition=IfCondition(LaunchConfiguration('use_base'))),
        Node(package='cat_capture', executable='panorama_capture',
             name='panorama_capture', output='screen',
             additional_env={'PYTHONNOUSERSITE': '1'},
             parameters=[{'output_dir': LaunchConfiguration('panorama_output_dir')}],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('enable_panorama'), "' == 'true' and '",
                 LaunchConfiguration('use_base'), "' == 'true' and '",
                 LaunchConfiguration('use_zed'), "' == 'true'"]))),
        Node(package='cat_capture', executable='panorama_rotate',
             name='panorama_rotate', output='screen',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('enable_panorama'), "' == 'true' and '",
                 LaunchConfiguration('use_base'), "' == 'true' and '",
                 LaunchConfiguration('use_zed'), "' == 'true'"]))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                share, 'launch', 'zed_sensors.launch.py'])),
            condition=IfCondition(LaunchConfiguration('use_zed')),
            launch_arguments={
                'serial_number': LaunchConfiguration('serial_number'),
                'zed_config': LaunchConfiguration('zed_config'),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                share, 'launch', 'rplidar_s1.launch.py'])),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_lidar'), "' == 'true' and '",
                LaunchConfiguration('lidar_source'), "' == 'rplidar'"])),
            launch_arguments={'serial_port': LaunchConfiguration('serial_port'),
                              'frame_id': rplidar_frame,
                              'front_blind_rear_angle_deg': LaunchConfiguration('rplidar_front_blind_rear_angle_deg'),
                              'filter_config': LaunchConfiguration('rplidar_filter_config'),
                              'mounting_roll': rplidar_roll,
                              'mounting_yaw': rplidar_yaw}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                share, 'launch', 'horizon.launch.py'])),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('use_lidar'), "' == 'true' and '",
                LaunchConfiguration('lidar_source'), "' == 'horizon'"])),
            launch_arguments={
                'config': LaunchConfiguration('horizon_config'),
                'user_config': LaunchConfiguration('horizon_user_config'),
                'imu_calibration': LaunchConfiguration('horizon_imu_calibration'),
                'enable_imu': LaunchConfiguration('horizon_enable_imu'),
                'show_rviz': 'false',
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('ublox_dgnss'), 'launch', PythonExpression([
                    "'gnss_rtk.launch.py' if '", LaunchConfiguration('gnss_mode'),
                    "' == 'rtk' else 'gnss_launch_compatible.launch.py'"])])),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('gnss_mode'), "' != 'off'"])),
            launch_arguments={'rtk_source': LaunchConfiguration('rtk_source'),
                              'frame_id': 'gnss_antenna_link',
                              'device_serial_string': LaunchConfiguration('gnss_serial')}.items()),
        Node(package='cat_bringup', executable='rviz_polar_grid', name='rviz_polar_grid',
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', PathJoinSubstitution([
                 share, 'rviz', 'experiment_robot.rviz'])],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
