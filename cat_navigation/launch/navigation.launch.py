"""Complete LiDAR-based Nav2 bringup for the experiment robot.

With ``slam:=true``, slam_toolbox publishes map -> odom while
building a map. By default, ``slam:=false`` uses saved map YAML files and Nav2
starts separate localization/navigation map servers plus the selected localizer.
In both cases this launch owns the base,
robot description, and RPLIDAR S1; do not start those nodes separately.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def map_nodes(context):
    """Validate paths before starting hardware and keep localization inputs isolated."""
    slam = LaunchConfiguration('slam').perform(context) == 'true'
    reset = LaunchConfiguration('use_gnss_reset').perform(context) == 'true'
    fusion = LaunchConfiguration('use_gnss_fusion').perform(context) == 'true'
    if reset or fusion:
        if slam:
            raise ValueError('GNSS localization requires saved-map localization')
        if fusion and LaunchConfiguration('localization_backend').perform(context) != 'gnss_emcl2':
            raise ValueError('GNSS fusion requires localization_backend:=gnss_emcl2')
        calibration = Path(LaunchConfiguration('gnss_map_params_file').perform(context)).expanduser()
        if not calibration.is_file():
            raise ValueError('GNSS localization requires an explicit gnss_map_params_file')
    localization = LaunchConfiguration('localization_map').perform(context)
    navigation = LaunchConfiguration('navigation_map').perform(context)
    if not slam and not localization:
        raise ValueError('slam:=false requires map:=... or localization_map:=...')
    if not slam and not navigation:
        navigation = localization
    for value in ([localization] if not slam else []) + ([navigation] if navigation else []):
        if not Path(value).expanduser().is_file():
            raise ValueError(f'Map YAML does not exist: {value}')
    actions = []
    if navigation:
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[{'use_sim_time': False, 'frame_id': 'map',
                              'yaml_filename': str(Path(navigation).expanduser().resolve())}],
                 output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation_map',
                 parameters=[{'autostart': True, 'node_names': ['map_server']}], output='screen'),
        ]
    if slam:
        mapper = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py'])),
            launch_arguments={'use_sim_time': 'false',
                              'slam_params_file': LaunchConfiguration('slam_params_file')}.items())
        # With a written navigation map, live SLAM must not overwrite /map.
        actions.append(GroupAction([SetRemap(src='/map', dst='/localization/map'), mapper])
                       if navigation else mapper)
    else:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('cat_navigation'), 'launch', 'localization.launch.py'])),
            launch_arguments={
                'map': str(Path(localization).expanduser().resolve()),
                'use_sim_time': 'false',
                'localization_backend': LaunchConfiguration('localization_backend'),
                'localization_params_file': LaunchConfiguration('localization_params_file'),
                'use_gnss_fusion': LaunchConfiguration('use_gnss_fusion'),
                'use_gnss_reset': LaunchConfiguration('use_gnss_reset'),
                'gnss_map_params_file': LaunchConfiguration('gnss_map_params_file'),
            }.items()))
    return actions


def waypoint_node(context):
    path = LaunchConfiguration('waypoints_file').perform(context)
    if not path:
        return []
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f'Waypoint YAML does not exist: {path}')
    return [Node(package='cat_navigation', executable='waypoint_route', name='waypoint_route',
                 parameters=[{'waypoints_file': str(path)}], output='screen')]


def generate_launch_description():
    share = FindPackageShare('cat_navigation')
    base_share = FindPackageShare('cat_bringup')
    nav2_share = FindPackageShare('nav2_bringup')
    params_file = LaunchConfiguration('params_file')
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'default_nav_to_pose_bt_xml': PathJoinSubstitution([
                share, 'config', 'behavior_trees', 'navigate_final.xml']),
            'default_nav_through_poses_bt_xml': PathJoinSubstitution([
                share, 'config', 'behavior_trees', 'navigate_through_poses.xml']),
        }, convert_types=True)
    robot_config = LaunchConfiguration('robot_config')
    manual_config = LaunchConfiguration('manual_config')

    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('localization_backend', default_value='gnss_emcl2',
                              choices=['gnss_emcl2', 'emcl2']),
        DeclareLaunchArgument('use_gnss_fusion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_gnss_reset', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gnss_map_params_file', default_value=''),
        DeclareLaunchArgument('gnss_mode', default_value='off',
            choices=['off', 'standalone', 'rtk']),
        DeclareLaunchArgument('rtk_source', default_value='cit', choices=['cit', 'matsudo']),
        DeclareLaunchArgument('gnss_serial', default_value=''),
        DeclareLaunchArgument('serial_number', default_value='10028118'),
        DeclareLaunchArgument('odom_source', default_value='lio', choices=['vio', 'wheel', 'lio']),
        DeclareLaunchArgument('use_zed', default_value=PythonExpression([
            "'false' if '", LaunchConfiguration('odom_source'), "' == 'lio' else 'true'"]),
            choices=['true', 'false']),
        DeclareLaunchArgument('enable_panorama', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('panorama_output_dir', default_value='~/ros2_ws/data/panorama'),
        DeclareLaunchArgument('odom_pose_mode', default_value='planar', choices=['planar', 'spatial']),
        DeclareLaunchArgument('zed_config', default_value=PythonExpression([
            "'", base_share, "/config/zed_vio.yaml' if '",
            LaunchConfiguration('odom_source'), "' == 'vio' else '",
            base_share, "/config/zed_sensors.yaml'"])),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        # cat_bringup receives rviz:=false; preserve the navigation display choice.
        DeclareLaunchArgument('navigation_rviz', default_value=LaunchConfiguration('rviz'),
                              choices=['true', 'false']),
        DeclareLaunchArgument(
            'map', default_value=PathJoinSubstitution([share, 'map', '19F_260928.yaml']),
            description='Localization map YAML (legacy alias). Required when slam:=false.'),
        DeclareLaunchArgument('localization_map', default_value=LaunchConfiguration('map'),
                              description='Unmodified map used only for localization.'),
        DeclareLaunchArgument('navigation_map',
                              default_value=PathJoinSubstitution([share, 'map', '19F_260928_Nav.yaml']),
                              description='Written map for Nav2; defaults to localization map or live SLAM.'),
        DeclareLaunchArgument('waypoints_file',
                              default_value=PathJoinSubstitution([share, 'map', '19F_waypoint.yaml']),
                              description='Optional waypoint YAML; load/display only until ~/start is called.'),
        DeclareLaunchArgument('serial_port', default_value='/dev/rplidar'),
        DeclareLaunchArgument('lidar_source', default_value='rplidar',
                              choices=['rplidar']),
        DeclareLaunchArgument('rplidar_mount', default_value='front',
                              choices=['front', 'custom']),
        DeclareLaunchArgument('rplidar_x', default_value='0.10019'),
        DeclareLaunchArgument('rplidar_y', default_value='0'),
        DeclareLaunchArgument('rplidar_z', default_value='0.260'),
        DeclareLaunchArgument('rplidar_roll', default_value='0'),
        DeclareLaunchArgument('rplidar_yaw', default_value='3.141592653589793'),
        DeclareLaunchArgument('localization_params_file', default_value=PathJoinSubstitution([
            share, 'config', 'emcl2.yaml'])),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([share, 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=PathJoinSubstitution([share, 'config', 'slam_toolbox.yaml'])),
        DeclareLaunchArgument('base_motor', default_value='cybergear',
                              choices=['cybergear', 'ddsm115']),
        DeclareLaunchArgument(
            'cybergear_config',
            default_value=PathJoinSubstitution([base_share, 'config', 'cybergear.yaml'])),
        DeclareLaunchArgument(
            'robot_config',
            default_value=PathJoinSubstitution([base_share, 'config', 'robot.yaml'])),
        DeclareLaunchArgument(
            'manual_config',
            default_value=PathJoinSubstitution([base_share, 'config', 'manual_control.yaml'])),

        OpaqueFunction(function=map_nodes),
        OpaqueFunction(function=waypoint_node),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                base_share, 'launch', 'bringup.launch.py'])),
            launch_arguments={
                'base_motor': LaunchConfiguration('base_motor'),
                'cybergear_config': LaunchConfiguration('cybergear_config'),
                'robot_config': robot_config, 'manual_config': manual_config,
                'zed_config': LaunchConfiguration('zed_config'),
                'odom_source': LaunchConfiguration('odom_source'),
                'odom_pose_mode': LaunchConfiguration('odom_pose_mode'),
                'use_zed': LaunchConfiguration('use_zed'),
                'enable_panorama': LaunchConfiguration('enable_panorama'),
                'panorama_output_dir': LaunchConfiguration('panorama_output_dir'),
                'gnss_mode': LaunchConfiguration('gnss_mode'),
                'rtk_source': LaunchConfiguration('rtk_source'),
                'gnss_serial': LaunchConfiguration('gnss_serial'),
                'serial_port': LaunchConfiguration('serial_port'),
                'lidar_source': LaunchConfiguration('lidar_source'),
                'rplidar_mount': LaunchConfiguration('rplidar_mount'),
                'rplidar_x': LaunchConfiguration('rplidar_x'),
                'rplidar_y': LaunchConfiguration('rplidar_y'),
                'rplidar_z': LaunchConfiguration('rplidar_z'),
                'rplidar_roll': LaunchConfiguration('rplidar_roll'),
                'rplidar_yaw': LaunchConfiguration('rplidar_yaw'),
                'serial_number': LaunchConfiguration('serial_number'),
                'require_navigation': 'true', 'rviz': 'false',
            }.items()),
        Node(package='cat_navigation', executable='navigation_guard',
             name='navigation_guard', output='screen', parameters=[{
                 'scan_frame': PythonExpression([
                     "'RPLIDAR_F' if '", LaunchConfiguration('rplidar_mount'),
                     "' == 'front' else 'RPLIDAR_custom'"])}]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', output='screen', parameters=[params_file]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='collision_monitor_lifecycle_manager', output='screen',
             parameters=[{'autostart': True, 'node_names': ['collision_monitor']}]),
        Node(
            package='rviz2', executable='rviz2', name='nav2_rviz', output='screen',
            arguments=['-d', PathJoinSubstitution([
                share, 'rviz', 'navigation.rviz'])],
            condition=IfCondition(LaunchConfiguration('navigation_rviz'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                nav2_share, 'launch', 'navigation_launch.py'])),
            launch_arguments={
                'use_sim_time': 'false',
                'autostart': 'true',
                'params_file': configured_params,
                'use_composition': 'False',
            }.items()),

    ])
