from math import hypot
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robot_fabric_description.platform import load_platform, load_runtime_profile, merge
from robot_fabric_navigation.configuration import navigation_parameters


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    platform_name = LaunchConfiguration('platform').perform(context)
    if mode not in ('mapping', 'operation'):
        raise ValueError('mode must be mapping or operation')
    profiles = Path(share('robot_fabric_description')) / 'platforms'
    profile_path = LaunchConfiguration('profile').perform(context)
    if platform_name == 'isaac_iw_hub' and not profile_path:
        raise ValueError('Informe profile com o platform.yaml da sessão Isaac')
    platform = (load_runtime_profile(profiles, profile_path) if profile_path
                else load_platform(profiles, platform_name))
    sim_time = platform.get('use_sim_time', True)
    use_sim_time_arg = str(sim_time).lower()
    nav_share = Path(share('robot_fabric_navigation'))
    upstream = Path(share('nav2_bringup'))
    actions = []
    parameters_dir = tempfile.TemporaryDirectory(prefix='robot-fabric-')
    actions.append(RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=lambda _: parameters_dir.cleanup())])))
    params = navigation_parameters(upstream / 'params/nav2_params.yaml',
                                   nav_share / 'config/common.yaml', platform, sim_time)
    scan_topic = platform['topics']['scan']
    footprint = params['local_costmap']['local_costmap']['ros__parameters']['footprint']
    monitor = params['collision_monitor']['ros__parameters']
    monitor['FootprintApproach']['points'] = footprint
    monitor['cmd_vel_in_topic'] = '/cmd_vel_smoothed'
    smoother = params['velocity_smoother']['ros__parameters']
    gate = Node(package='robot_fabric_navigation', executable='motion_gate',
                        parameters=[{'use_sim_time': sim_time, 'require_map': True,
                                     'command_sink': platform.get('command_sink', ''),
                                     'scan_topic': scan_topic,
                                     'max_forward': smoother['max_velocity'][0],
                                     'max_reverse': -smoother['min_velocity'][0],
                                     'max_yaw_rate': smoother['max_velocity'][2]}], output='screen')
    actions.extend([
        RegisterEventHandler(OnProcessExit(
            target_action=gate, on_exit=[EmitEvent(event=Shutdown(reason='Motion gate stopped'))])),
        gate,
    ])
    params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
        nav_share / 'config/replan.xml')
    if mode == 'mapping':
        global_costmap = params['global_costmap']['global_costmap']['ros__parameters']
        global_costmap['track_unknown_space'] = True
        planner = params['planner_server']['ros__parameters']['GridBased']
        planner.update(allow_unknown=False, tolerance=0.10)
        params['bt_navigator']['ros__parameters']['navigators'] = ['navigate_to_pose']
        params_file = Path(parameters_dir.name) / 'nav2-mapping.yaml'
        params_file.write_text(yaml.safe_dump(params))
        clearance = max(hypot(x, y) for x, y in yaml.safe_load(footprint)) + 0.10
        slam_share = Path(share('slam_toolbox'))
        params = merge(yaml.safe_load((slam_share / 'config/mapper_params_online_async.yaml').read_text()),
                       yaml.safe_load((nav_share / 'config/slam.yaml').read_text()))
        params['slam_toolbox']['ros__parameters']['max_laser_range'] = platform['sensors']['scan']['max_range']
        params['slam_toolbox']['ros__parameters']['scan_topic'] = scan_topic
        posegraph = LaunchConfiguration('posegraph').perform(context)
        if posegraph:
            prefix = Path(posegraph).expanduser().resolve()
            if not all(Path(str(prefix) + ext).is_file() for ext in ('.posegraph', '.data')):
                raise ValueError('posegraph requires a saved prefix with .posegraph and .data')
            params['slam_toolbox']['ros__parameters'].update(
                map_file_name=str(prefix), map_start_at_dock=True)
        params['slam_toolbox']['ros__parameters']['use_sim_time'] = sim_time
        slam_file = Path(parameters_dir.name) / 'slam.yaml'
        slam_file.write_text(yaml.safe_dump(params))
        nodes = [
            ('nav2_planner', 'planner_server', []),
            ('nav2_controller', 'controller_server', [('cmd_vel', '/cmd_vel_explore')]),
            ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', '/cmd_vel_mapping')]),
            ('nav2_collision_monitor', 'collision_monitor', []),
            ('nav2_bt_navigator', 'bt_navigator', []),
        ]
        actions.extend(
            Node(package=package, executable=name, name=name, parameters=[str(params_file)],
                 remappings=remappings, output='screen')
            for package, name, remappings in nodes
        )
        explorer = Node(package='robot_fabric_navigation', executable='frontier_explorer',
                        parameters=[{'use_sim_time': sim_time, 'frontier_clearance': clearance}],
                        output='screen')
        actions.extend([
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_mapping_motion',
                 parameters=[{'use_sim_time': sim_time, 'autostart': True,
                              'node_names': [name for _, name, _ in nodes]}], output='screen'),
            RegisterEventHandler(OnProcessExit(
                target_action=explorer, on_exit=[EmitEvent(event=Shutdown(reason='Frontier explorer stopped'))])),
            explorer,
        ])
        # Use upstream lifecycle transitions instead of leaving the SLAM node inactive.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam_share / 'launch/online_async_launch.py')),
            launch_arguments={'slam_params_file': str(slam_file), 'use_sim_time': use_sim_time_arg,
                              'autostart': 'true', 'use_lifecycle_manager': 'false'}.items()))
    else:
        map_file = Path(LaunchConfiguration('map').perform(context)).expanduser()
        if not map_file.is_file():
            raise ValueError('operation requires map:=/absolute/path/map.yaml')
        params_file = Path(parameters_dir.name) / 'nav2.yaml'
        params_file.write_text(yaml.safe_dump(params))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(upstream / 'launch/bringup_launch.py')),
            launch_arguments={'map': str(map_file.resolve()), 'params_file': str(params_file),
                              'use_sim_time': use_sim_time_arg, 'autostart': 'true', 'slam': 'false',
                              'use_composition': 'False'}.items()))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2',
                            arguments=['-d', str(nav_share / 'rviz/robot_fabric.rviz')],
                            remappings=[('/scan', scan_topic)],
                            parameters=[{'use_sim_time': sim_time}], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping'),
        DeclareLaunchArgument('profile', default_value=''),
        DeclareLaunchArgument('platform', default_value='carter_reference'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('posegraph', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
