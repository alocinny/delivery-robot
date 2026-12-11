from pathlib import Path
import hashlib

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml
from robot_fabric_description.platform import load_runtime_profile


def setup(context):
    names = ('mode', 'platform', 'map', 'rviz', 'posegraph', 'profile')
    settings = {key: LaunchConfiguration(key).perform(context) for key in names}
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(share('robot_fabric_navigation')) / 'launch/navigation.launch.py')),
        launch_arguments=settings.items())]
    if settings['mode'] == 'operation':
        profile = settings['profile']
        sim_time = (load_runtime_profile(Path(share('robot_fabric_description')) / 'platforms',
                                         profile)['use_sim_time'] if profile else True)
        map_file = Path(settings['map']).expanduser().resolve()
        metadata = map_file.read_bytes()
        image = map_file.parent / yaml.safe_load(metadata)['image']
        digest = hashlib.sha256(metadata + b'\0' + image.read_bytes()).hexdigest()[:20]
        override = LaunchConfiguration('stations_file').perform(context)
        if override and not sim_time:
            raise ValueError('Em hardware, o catálogo é vinculado ao mapa e fica ao lado dele.')
        stations = Path(override).expanduser() if override else map_file.parent / f'stations-{digest}.json'
        mission = Node(package='robot_fabric_missions', executable='mission_server', output='screen',
                       parameters=[{'use_sim_time': sim_time,
                                    'stations_file': str(stations.resolve()), 'require_motion_gate': True}])
        actions.extend([
            RegisterEventHandler(OnProcessExit(
                target_action=mission, on_exit=[EmitEvent(event=Shutdown(reason='Mission server stopped'))])),
            mission,
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('platform', default_value='carter_reference'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('posegraph', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('profile', default_value=''),
        DeclareLaunchArgument('stations_file', default_value=''),
        OpaqueFunction(function=setup),
    ])
