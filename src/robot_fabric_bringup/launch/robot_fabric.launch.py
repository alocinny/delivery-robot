from pathlib import Path
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('platform', default_value='carter_reference'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('posegraph', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('stations_file', default_value=str(Path.cwd() / '.runtime/stations.json')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(share('robot_fabric_navigation')) / 'launch/navigation.launch.py')),
            launch_arguments={key: LaunchConfiguration(key) for key in ('mode', 'platform', 'map', 'rviz', 'posegraph')}.items()),
        Node(package='robot_fabric_missions', executable='mission_server', output='screen',
             parameters=[{'use_sim_time': True, 'stations_file': LaunchConfiguration('stations_file')}],
             condition=IfCondition(PythonExpression(["'", mode, "' == 'operation'"]))),
    ])
