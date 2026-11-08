from pathlib import Path
import yaml
from robot_fabric_description.platform import merge


def navigation_parameters(base_file, common_file, platform):
    params = merge(yaml.safe_load(Path(base_file).read_text()),
                   yaml.safe_load(Path(common_file).read_text()))
    params = merge(params, platform['nav2'])
    # Stamp all node scopes, including nested costmaps, with the simulation clock.
    def clock(tree):
        if isinstance(tree, dict):
            for key, value in tree.items():
                if key == 'ros__parameters':
                    value['use_sim_time'] = True
                else:
                    clock(value)
    clock(params)
    return params
