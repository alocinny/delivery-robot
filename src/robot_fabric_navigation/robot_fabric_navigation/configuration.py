from pathlib import Path

import yaml
from robot_fabric_description.platform import merge


def navigation_parameters(base_file, common_file, platform, use_sim_time=True):
    params = merge(yaml.safe_load(Path(base_file).read_text()),
                   yaml.safe_load(Path(common_file).read_text()))
    params = merge(params, platform['nav2'])
    scan_topic = platform['topics']['scan']
    params['amcl']['ros__parameters']['scan_topic'] = scan_topic
    params['collision_monitor']['ros__parameters']['scan']['topic'] = scan_topic
    for name in ('local_costmap', 'global_costmap'):
        params[name][name]['ros__parameters']['obstacle_layer']['scan']['topic'] = scan_topic

    def set_clock(scopes):
        for key, value in scopes.items():
            if key == 'ros__parameters':
                value['use_sim_time'] = use_sim_time
            elif isinstance(value, dict):
                set_clock(value)

    set_clock(params)
    return params
