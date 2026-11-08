#!/usr/bin/env python3
"""Save sensor-derived occupancy plus the SLAM pose graph; refuse stale output."""
import argparse
from pathlib import Path
import subprocess
import sys
import time
import rclpy
from slam_toolbox.srv import SerializePoseGraph


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix', help='Absolute output path without extension')
    args = parser.parse_args()
    prefix = Path(args.prefix).expanduser().resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    outputs = [prefix.with_suffix(ext) for ext in ('.yaml', '.pgm', '.posegraph', '.data')]
    if prefix.suffix or any(p.exists() for p in outputs):
        parser.error('Use a new prefix without extension; existing map files are preserved')
    rclpy.init()
    node = rclpy.create_node('robot_fabric_save_map')
    try:
        client = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError('SLAM serialization service unavailable')
        request = SerializePoseGraph.Request(filename=str(prefix))
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        if not future.done() or future.result().result != 0:
            raise RuntimeError('SLAM graph serialization failed')
        subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(prefix),
                        '--ros-args', '-p', 'use_sim_time:=true'], check=True, timeout=40)
        if not all(p.is_file() and p.stat().st_size for p in outputs):
            raise RuntimeError('Expected fresh map and posegraph artifacts are missing')
        print('Saved: ' + ', '.join(str(p) for p in outputs))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
