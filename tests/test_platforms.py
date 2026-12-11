from pathlib import Path
import pytest
import yaml
from robot_fabric_description.platform import load_platform, merge
from robot_fabric_navigation.configuration import navigation_parameters

ROOT = Path(__file__).resolve().parents[1]
PROFILES = ROOT / 'src/robot_fabric_description/platforms'


def test_profiles_change_sensor_and_limits_without_mission_changes():
    first = load_platform(PROFILES, 'carter_reference')
    second = load_platform(PROFILES, 'carter_short_range')
    assert first['sensors']['scan']['max_range'] == 12
    assert second['sensors']['scan']['max_range'] == 6
    assert second['sensors']['scan']['type'] == first['sensors']['scan']['type']
    assert second['nav2']['controller_server']['ros__parameters']['FollowPath']['vx_max'] == .2
    assert first['nav2']['controller_server']['ros__parameters']['FollowPath']['vx_max'] == .3


def test_merge_does_not_mutate_inputs():
    base = {'a': {'b': 1, 'c': 2}}
    assert merge(base, {'a': {'b': 3}}) == {'a': {'b': 3, 'c': 2}}
    assert base == {'a': {'b': 1, 'c': 2}}


@pytest.mark.parametrize('name', ['../secrets', '/tmp/test', 'Bad', 'a/b'])
def test_profile_path_rejected(name):
    with pytest.raises(ValueError):
        load_platform(PROFILES, name)


def test_cycle_rejected(tmp_path):
    (tmp_path / 'a.yaml').write_text('extends: b')
    (tmp_path / 'b.yaml').write_text('extends: a')
    with pytest.raises(ValueError, match='Cyclic'):
        load_platform(tmp_path, 'a')


def test_nav_overlay_preserves_defaults_and_uses_clock(tmp_path):
    path = tmp_path / 'base.yaml'
    path.write_text('bt_navigator:\n  ros__parameters:\n    some_upstream_value: 42\n')
    common = ROOT / 'src/robot_fabric_navigation/config/common.yaml'
    params = navigation_parameters(path, common, load_platform(PROFILES, 'carter_short_range'))
    assert params['bt_navigator']['ros__parameters']['some_upstream_value'] == 42
    assert params['bt_navigator']['ros__parameters']['use_sim_time'] is True
    assert params['local_costmap']['local_costmap']['ros__parameters']['use_sim_time'] is True
    assert params['controller_server']['ros__parameters']['FollowPath']['motion_model'] == 'DiffDrive'
    assert params['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']['scan']['raytrace_max_range'] == 6


def test_hardware_uses_measured_limits_without_simulation_clock(tmp_path):
    from robot_fabric_description.platform import load_hardware_platform

    path = tmp_path / 'physical.yaml'
    path.write_text(yaml.safe_dump({'hardware': {
        'model': 'Base de bancada',
        'driver_node': '/mobile/base_driver',
        'footprint': [[0.4, 0.25], [-0.4, 0.25], [-0.4, -0.25], [0.4, -0.25]],
        'scan_max_range': 8.0,
        'max_forward': 0.2,
        'max_yaw_rate': 0.6,
        'linear_acceleration': 0.4,
        'angular_acceleration': 0.6,
        'driver_watchdog_seconds': 0.25,
    }}))
    profile = load_hardware_platform(PROFILES, path)
    assert profile['command_sink'] == '/mobile/base_driver'
    base = tmp_path / 'base.yaml'
    base.write_text('{}')
    common = ROOT / 'src/robot_fabric_navigation/config/common.yaml'
    params = navigation_parameters(base, common, profile, use_sim_time=False)
    controller = params['controller_server']['ros__parameters']
    local = params['local_costmap']['local_costmap']['ros__parameters']
    assert controller['use_sim_time'] is False
    assert local['use_sim_time'] is False
    assert controller['FollowPath']['vx_min'] == 0.0
    assert controller['FollowPath']['vx_max'] == 0.2
    assert local['obstacle_layer']['scan']['raytrace_max_range'] == 8.0


def test_placeholder_hardware_profile_cannot_launch():
    from robot_fabric_description.platform import load_hardware_platform

    with pytest.raises(ValueError, match='modelo'):
        load_hardware_platform(PROFILES, PROFILES / 'hardware.example.yaml')


def test_isaac_front_scan_reaches_both_costmaps_and_localization(tmp_path):
    base = tmp_path / 'base.yaml'
    base.write_text('{}')
    common = ROOT / 'src/robot_fabric_navigation/config/common.yaml'
    profile = load_platform(PROFILES, 'isaac_iw_hub')
    params = navigation_parameters(base, common, profile)
    assert params['amcl']['ros__parameters']['scan_topic'] == '/scan_front'
    assert params['collision_monitor']['ros__parameters']['scan']['topic'] == '/scan_front'
    for name in ('local_costmap', 'global_costmap'):
        assert params[name][name]['ros__parameters']['obstacle_layer']['scan']['topic'] == '/scan_front'


def test_runtime_profile_uses_relative_isaac_geometry(tmp_path):
    from robot_fabric_description.platform import load_runtime_profile

    profile_path = tmp_path / 'platform.yaml'
    profile_path.write_text('backend: sitl\nplatform: isaac_iw_hub\nfootprint_file: footprint.json\n')
    (tmp_path / 'footprint.json').write_text('[[-1, -2], [1, -2], [1, 2], [-1, 2]]')
    profile = load_runtime_profile(PROFILES, profile_path)
    assert profile['use_sim_time'] is True
    assert profile['topics']['scan'] == '/scan_front'
    assert yaml.safe_load(profile['nav2']['local_costmap']['local_costmap']['ros__parameters']
                          ['footprint']) == [[-1, -2], [1, -2], [1, 2], [-1, 2]]
    (tmp_path / 'footprint.json').unlink()
    with pytest.raises(FileNotFoundError):
        load_runtime_profile(PROFILES, profile_path)
