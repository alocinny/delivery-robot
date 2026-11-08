"""Load concrete profiles and small overrides, rejecting unsafe/incomplete selections."""
from copy import deepcopy
from pathlib import Path
import re
import yaml


def merge(base, override):
    result = deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = merge(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def load_platform(directory, name, seen=None):
    if not re.fullmatch(r'[a-z][a-z0-9_]*', name):
        raise ValueError('Invalid platform name')
    seen = set() if seen is None else set(seen)
    if name in seen:
        raise ValueError('Cyclic platform inheritance')
    seen.add(name)
    profile = yaml.safe_load((Path(directory) / (name + '.yaml')).read_text())
    parent = profile.pop('extends', None)
    if parent:
        profile = merge(load_platform(directory, parent, seen), profile)
    required = {'simulator', 'frames', 'topics', 'sensors', 'nav2'}
    if not required.issubset(profile):
        raise ValueError('Incomplete platform profile')
    if profile['frames'] != {'map': 'map', 'odom': 'odom', 'base': 'base_link'}:
        raise ValueError('This initial integration requires map/odom/base_link bridge frames')
    return profile
