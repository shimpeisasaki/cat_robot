"""Inspect the robot's fixed geometry in RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('cat_bringup')
    model = PathJoinSubstitution([share, 'urdf', 'experiment_robot.urdf.xacro'])
    description = Command([
        FindExecutable(name='xacro'), ' "', model, '" use_zed:=',
        LaunchConfiguration('use_zed'),
    ])
    config = PathJoinSubstitution([share, 'rviz', 'robot_model.rviz'])
    return LaunchDescription([
        DeclareLaunchArgument('use_zed', default_value='true', choices=['true', 'false'],
                              description='Show the ZED-M geometry and frames'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
             output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', config],
             output='screen', on_exit=Shutdown(reason='Robot model preview closed')),
    ])
