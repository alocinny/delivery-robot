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
