from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_fabric_description.platform import load_platform, merge
from robot_fabric_navigation.configuration import navigation_parameters


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    platform_name = LaunchConfiguration('platform').perform(context)
    if mode not in ('mapping', 'operation'):
        raise ValueError('mode must be mapping or operation')
    platform = load_platform(Path(share('robot_fabric_description')) / 'platforms', platform_name)
    nav_share = Path(share('robot_fabric_navigation'))
    upstream = Path(share('nav2_bringup'))
    actions = []
    if mode == 'mapping':
        slam_share = Path(share('slam_toolbox'))
        params = merge(yaml.safe_load((slam_share / 'config/mapper_params_online_async.yaml').read_text()),
                       yaml.safe_load((nav_share / 'config/slam.yaml').read_text()))
        params['slam_toolbox']['ros__parameters']['max_laser_range'] = platform['sensors']['scan']['max_range']
        posegraph = LaunchConfiguration('posegraph').perform(context)
        if posegraph:
            prefix = Path(posegraph).expanduser().resolve()
            if not all(Path(str(prefix) + ext).is_file() for ext in ('.posegraph', '.data')):
                raise ValueError('posegraph requires a saved prefix with .posegraph and .data')
            params['slam_toolbox']['ros__parameters'].update(
                map_file_name=str(prefix), map_start_at_dock=True)
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='robot-fabric-slam-', delete=False) as f:
            yaml.safe_dump(params, f)
            slam_file = f.name
        # Use upstream lifecycle transitions instead of leaving the SLAM node inactive.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam_share / 'launch/online_async_launch.py')),
            launch_arguments={'slam_params_file': slam_file, 'use_sim_time': 'true',
                              'autostart': 'true', 'use_lifecycle_manager': 'false'}.items()))
    else:
        map_file = Path(LaunchConfiguration('map').perform(context)).expanduser()
        if not map_file.is_file():
            raise ValueError('operation requires map:=/absolute/path/map.yaml')
        params = navigation_parameters(upstream / 'params/nav2_params.yaml',
                                       nav_share / 'config/common.yaml', platform)
        # Keep generated files alive for respawn; they live outside repository source.
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', prefix='robot-fabric-', delete=False) as f:
            yaml.safe_dump(params, f)
            params_file = f.name
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(upstream / 'launch/bringup_launch.py')),
            launch_arguments={'map': str(map_file.resolve()), 'params_file': params_file,
                              'use_sim_time': 'true', 'autostart': 'true', 'slam': 'false',
                              'use_composition': 'False'}.items()))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(nav_share / 'rviz/robot_fabric.rviz')],
                            parameters=[{'use_sim_time': True}], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('platform', default_value='carter_reference'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('posegraph', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
