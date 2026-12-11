#!/usr/bin/env python3
"""Export the occupancy image and, when available, the SLAM pose graph."""
import argparse
import math
from pathlib import Path
import shutil
import sys
import tempfile
from time import monotonic

import yaml


def publish(files):
    """Publish a batch without replacing user files. List its metadata last."""
    created = []
    try:
        for source, target in files:
            with target.open('xb') as output:
                created.append(target)
                with source.open('rb') as data:
                    shutil.copyfileobj(data, output)
    except (OSError, KeyboardInterrupt):
        for path in reversed(created):
            path.unlink(missing_ok=True)
        raise


def write_occupancy(grid, prefix):
    info = grid.info
    width, height, resolution = info.width, info.height, info.resolution
    if (width <= 0 or height <= 0 or len(grid.data) != width * height
            or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError('A grade de /map está vazia ou tem dimensões inválidas.')
    origin = info.origin
    q = origin.orientation
    x, y = origin.position.x, origin.position.y
    if not all(math.isfinite(v) for v in (x, y, q.x, q.y, q.z, q.w)):
        raise ValueError('A origem da grade de /map é inválida.')
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    pgm, metadata = prefix.with_suffix('.pgm'), prefix.with_suffix('.yaml')
    with pgm.open('wb') as image:
        image.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        for row in range(height - 1, -1, -1):
            values = grid.data[row * width:(row + 1) * width]
            image.write(bytes(254 if 0 <= cell <= 25 else
                              0 if 65 <= cell <= 100 else 205 for cell in values))
    metadata.write_text(yaml.safe_dump({
        'image': pgm.name, 'mode': 'trinary', 'resolution': float(resolution),
        'origin': [float(x), float(y), yaw], 'negate': 0,
        'occupied_thresh': 0.65, 'free_thresh': 0.196,
    }, sort_keys=False, allow_unicode=True), encoding='utf-8')


def current_grid(node, rclpy):
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    grid = None

    def receive(message):
        nonlocal grid
        if message.info.width and message.info.height:
            grid = message

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    subscription = node.create_subscription(OccupancyGrid, '/map', receive, qos)
    try:
        deadline = monotonic() + 15.0
        while grid is None and rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if grid is None:
            raise RuntimeError('Nenhuma grade foi recebida em /map. Confira o mapa no RViz e tente novamente.')
        return grid
    finally:
        node.destroy_subscription(subscription)


def serialize_graph(node, rclpy, prefix):
    from slam_toolbox.srv import SerializePoseGraph

    client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('serviço /slam_toolbox/serialize_map indisponível')
        future = client.call_async(SerializePoseGraph.Request(filename=str(prefix)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=25)
        if not future.done():
            raise RuntimeError('tempo limite aguardando /slam_toolbox/serialize_map')
        response = future.result()
        if response is None or response.result != 0:
            status = response.result if response is not None else 'sem resposta'
            raise RuntimeError(f'/slam_toolbox/serialize_map retornou {status}')
        for extension in ('.posegraph', '.data'):
            path = prefix.with_suffix(extension)
            if not path.is_file() or not path.stat().st_size:
                raise RuntimeError(f'o SLAM não gravou {path.name}')
    finally:
        node.destroy_client(client)


def save(node, rclpy, prefix):
    extensions = ('.pgm', '.yaml', '.posegraph', '.data')
    if not prefix.name or prefix.suffix or any(prefix.with_suffix(ext).exists() for ext in extensions):
        raise ValueError('Escolha um prefixo novo, como maps/fabrica/map, sem a extensão .yaml.')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    grid = current_grid(node, rclpy)
    with tempfile.TemporaryDirectory(prefix='.map-', dir=prefix.parent) as directory:
        staged = Path(directory) / prefix.name
        write_occupancy(grid, staged)
        publish((staged.with_suffix(ext), prefix.with_suffix(ext)) for ext in extensions[:2])
        print(f'Mapa de ocupação salvo em {prefix.with_suffix(".yaml")}', flush=True)
        try:
            serialize_graph(node, rclpy, staged)
            publish((staged.with_suffix(ext), prefix.with_suffix(ext)) for ext in extensions[2:])
        except (ImportError, RuntimeError, OSError, ValueError) as error:
            print(f'Aviso: grafo SLAM indisponível ({error}). '
                  'O YAML e a imagem salvos podem ser usados no modo operation.', file=sys.stderr, flush=True)
        else:
            print(f'Grafo SLAM salvo em {prefix.with_suffix(".posegraph")}', flush=True)


def main():
    import rclpy
    from rclpy.parameter import Parameter

    parser = argparse.ArgumentParser()
    parser.add_argument('prefix', help='Caminho de saída sem extensão')
    parser.add_argument('--use-sim-time', default='true', choices=('true', 'false'))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('robot_fabric_save_map',
                             parameter_overrides=[Parameter('use_sim_time', value=args.use_sim_time == 'true')])
    try:
        save(node, rclpy, Path(args.prefix).expanduser().resolve())
    except (RuntimeError, ValueError, OSError) as error:
        parser.exit(1, f'{error}\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
