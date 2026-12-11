#!/usr/bin/env python3
"""Export the occupancy image and pose graph from an active SLAM session."""
import argparse
from pathlib import Path
import os
import subprocess
import tempfile

import rclpy
from slam_toolbox.srv import SerializePoseGraph


def save(node, prefix, use_sim_time):
    extensions = ('.pgm', '.posegraph', '.data', '.yaml')
    outputs = [prefix.with_suffix(extension) for extension in extensions]
    if prefix.suffix or any(path.exists() for path in outputs):
        raise ValueError('Escolha um prefixo novo e sem extensão.')
    prefix.parent.mkdir(parents=True, exist_ok=True)
    client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
    if not client.wait_for_service(timeout_sec=10):
        raise RuntimeError('Serviço de serialização do SLAM indisponível')

    with tempfile.TemporaryDirectory(prefix='.map-', dir=prefix.parent) as directory:
        staged = Path(directory) / prefix.name
        future = client.call_async(SerializePoseGraph.Request(filename=str(staged)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done() or future.result().result != 0:
            raise RuntimeError('Falha ao serializar o grafo do SLAM')
        subprocess.run(
            ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(staged),
             '--fmt', 'pgm', '--ros-args', '-p', f'use_sim_time:={use_sim_time}'],
            check=True, timeout=40,
        )
        files = [staged.with_suffix(extension) for extension in extensions]
        if not all(path.is_file() and path.stat().st_size for path in files):
            raise RuntimeError('A exportação não gerou os quatro artefatos esperados')
        published = []
        try:
            # Publish the YAML last. Hard links reject concurrent writers without overwrite.
            for source, target in zip(files, outputs):
                os.link(source, target)
                published.append(target)
        except OSError:
            for target in published:
                target.unlink()
            raise
    print('Mapa e grafo salvos em ' + str(prefix))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix', help='Caminho de saída sem extensão')
    parser.add_argument('--use-sim-time', default='true', choices=('true', 'false'))
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('robot_fabric_save_map')
    try:
        save(node, Path(args.prefix).expanduser().resolve(), args.use_sim_time)
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError) as error:
        parser.exit(1, f'{error}\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
