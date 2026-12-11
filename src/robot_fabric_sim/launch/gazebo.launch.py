from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    assets = Path(share('robot_fabric_sim'))
    headless = LaunchConfiguration('headless').perform(context)
    options = ['-s', '--headless-rendering'] if headless == 'true' else []
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', *options, str(assets / 'worlds/factory.sdf')], output='screen',
    )
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='gazebo_bridge',
                  parameters=[{'config_file': str(assets / 'config/gazebo_bridge.yaml')}],
                  output='screen')
    names = ('mode', 'rviz', 'map', 'posegraph')
    bringup_arguments = {name: LaunchConfiguration(name) for name in names}
    bringup_arguments['platform'] = 'gazebo_reference'
    return [
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo, on_exit=[EmitEvent(event=Shutdown(reason='Gazebo stopped'))])),
        RegisterEventHandler(OnProcessExit(
            target_action=bridge, on_exit=[EmitEvent(event=Shutdown(reason='ROS-Gazebo bridge stopped'))])),
        gazebo,
        bridge,
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.22', '--frame-id', 'base_link', '--child-frame-id', 'laser']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(
                Path(share('robot_fabric_bringup')) / 'launch/robot_fabric.launch.py')),
            launch_arguments=bringup_arguments.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('posegraph', default_value=''),
        OpaqueFunction(function=setup),
    ])
