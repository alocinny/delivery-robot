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


def load_hardware_platform(directory, path):
    """Generate the Nav2 overlay from the measured commissioning profile."""
    import math

    data = yaml.safe_load(Path(path).expanduser().read_text())
    hardware = data.get('hardware') if isinstance(data, dict) else None
    if not isinstance(hardware, dict) or not str(hardware.get('model', '') or '').strip():
        raise ValueError('O perfil físico deve identificar o modelo da base')

    driver_node = hardware.get('driver_node')
    if not isinstance(driver_node, str) or not re.fullmatch(
        r'(?:/[A-Za-z_][A-Za-z0-9_]*)+', driver_node
    ):
        raise ValueError('driver_node deve informar o nome ROS completo do driver')
    if not isinstance(hardware['model'], str):
        raise ValueError('O modelo da base deve ser um nome')

    def positive(key):
        number = hardware.get(key)
        if not isinstance(number, (int, float)) or isinstance(number, bool):
            raise ValueError(f'{key} deve ser numérico')
        if not math.isfinite(number) or number <= 0:
            raise ValueError(f'{key} deve ser positivo e finito')
        return float(number)

    polygon = hardware.get('footprint')
    if not isinstance(polygon, list) or len(polygon) < 3:
        raise ValueError('Meça e preencha o footprint da base com carga')
    for point in polygon:
        if not isinstance(point, list) or len(point) != 2 or not all(
            type(value) in (int, float) and math.isfinite(value) for value in point
        ):
            raise ValueError('Cada vértice do footprint deve conter dois números finitos')

    # A convex polygon containing base_link avoids self-intersections and ambiguous hulls.
    edges = list(zip(polygon, polygon[1:] + polygon[:1]))
    winding = None
    for a, b in edges:
        origin_cross = a[0] * b[1] - a[1] * b[0]
        if origin_cross == 0:
            raise ValueError('A origem base_link deve ficar dentro do footprint')
        sign = math.copysign(1, origin_cross)
        if winding is not None and winding != sign:
            raise ValueError('Vértices devem contornar o footprint em ordem')
        winding = sign
        if any(sign * ((b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])) < -1e-9
               for p in polygon):
            raise ValueError('O footprint deve ser convexo')
    if len({tuple(p) for p in polygon}) != len(polygon):
        raise ValueError('O footprint contém vértices repetidos')

    scan_range = positive('scan_max_range')
    forward = positive('max_forward')
    yaw_rate = positive('max_yaw_rate')
    linear_accel = positive('linear_acceleration')
    angular_accel = positive('angular_acceleration')
    if positive('driver_watchdog_seconds') > 0.5:
        raise ValueError('O watchdog do driver deve expirar em até 0,5 s para este roteiro')
    # Hardware starts with forward-only translation. Spin and reverse recoveries
    # are separately disabled in common navigation settings.
    profile = load_platform(directory, 'carter_reference')
    profile['command_sink'] = driver_node
    profile['sensors']['scan']['max_range'] = scan_range
    profile['nav2']['controller_server']['ros__parameters']['FollowPath'].update(
        vx_max=forward, vx_min=0.0, wz_max=yaw_rate,
        ax_max=linear_accel, ax_min=-linear_accel, az_max=angular_accel,
        CostCritic={'consider_footprint': True},
    )
    profile['nav2']['velocity_smoother']['ros__parameters'].update(
        max_velocity=[forward, 0.0, yaw_rate], min_velocity=[0.0, 0.0, -yaw_rate],
        max_accel=[linear_accel, 0.0, angular_accel],
        max_decel=[-linear_accel, 0.0, -angular_accel],
    )
    for name in ('local_costmap', 'global_costmap'):
        params = profile['nav2'][name][name]['ros__parameters']
        params['footprint'] = str(polygon)
        params['obstacle_layer']['scan'].update(
            obstacle_max_range=scan_range * 0.85, raytrace_max_range=scan_range,
        )
    return profile


def load_runtime_profile(directory, profile_path):
    """Resolve the backend configuration while keeping the same application nodes."""
    import json
    import math

    path = Path(profile_path).expanduser().resolve()
    data = yaml.safe_load(path.read_text())
    backend = data.get('backend') if isinstance(data, dict) else None
    if backend == 'real':
        platform = load_hardware_platform(directory, path)
    elif backend == 'sitl':
        name = data.get('platform')
        if not isinstance(name, str):
            raise ValueError('Informe platform no perfil SITL')
        if 'hardware' in data:
            raise ValueError('O perfil SITL não pode conter uma configuração de hardware')
        platform = load_platform(directory, name)
        geometry = data.get('footprint_file')
        if name == 'isaac_iw_hub' and not geometry:
            raise ValueError('Informe footprint_file com a geometria da sessão Isaac')
        if geometry is not None and (not isinstance(geometry, str) or not geometry):
            raise ValueError('footprint_file deve indicar um arquivo de geometria')
        if geometry:
            geometry_path = path.parent / Path(geometry).expanduser()
            polygon = json.loads(geometry_path.read_text())
            if (not isinstance(polygon, list) or len(polygon) != 4 or
                    any(not isinstance(point, list) or len(point) != 2 or
                        any(type(value) not in (float, int) or not math.isfinite(value)
                            for value in point) for point in polygon)):
                raise ValueError('O arquivo de geometria SITL deve conter quatro pontos finitos')
            xs, ys = zip(*polygon)
            if not min(xs) < 0 < max(xs) or not min(ys) < 0 < max(ys):
                raise ValueError('A geometria SITL precisa conter base_link')
            contour = [[min(xs), min(ys)], [max(xs), min(ys)], [max(xs), max(ys)], [min(xs), max(ys)]]
            for key in ('local_costmap', 'global_costmap'):
                platform['nav2'][key][key]['ros__parameters']['footprint'] = json.dumps(contour)
    else:
        raise ValueError('Informe backend: sitl ou backend: real no perfil')

    scan = data.get('scan_topic', platform['topics']['scan'])
    if not isinstance(scan, str) or not re.fullmatch(r'(?:/[A-Za-z_][A-Za-z0-9_]*)+', scan):
        raise ValueError('scan_topic deve ser um tópico ROS absoluto')
    platform['topics']['scan'] = scan
    platform['use_sim_time'] = backend == 'sitl'
    return platform
