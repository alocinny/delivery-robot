#!/usr/bin/env python3
"""Delivery client with Ctrl+C cancellation that keeps ROS alive for the handshake."""
import argparse
import signal
import threading
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from robot_fabric_interfaces.action import Deliver


def wait(node, future, timeout=None):
    deadline = None if timeout is None else time.monotonic() + timeout
    while rclpy.ok() and not future.done():
        rclpy.spin_once(node, timeout_sec=.1)
        if deadline is not None and time.monotonic() > deadline:
            raise TimeoutError('Action response timed out; inspect server state')
    if not future.done():
        raise RuntimeError('ROS stopped before response')
    return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source')
    parser.add_argument('destination')
    args = parser.parse_args()
    interrupted = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    previous = signal.signal(signal.SIGINT, lambda *_: interrupted.set())
    node = rclpy.create_node('delivery_client')
    try:
        client = ActionClient(node, Deliver, 'deliver')
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError('Delivery server unavailable')
        handle = wait(node, client.send_goal_async(
            Deliver.Goal(source=args.source, destination=args.destination),
            feedback_callback=lambda msg: print(msg.feedback.state,
                                               msg.feedback.distance_remaining, flush=True)), 15)
        if not handle.accepted:
            raise RuntimeError('Delivery rejected')
        future = handle.get_result_async()
        while not future.done():
            rclpy.spin_once(node, timeout_sec=.1)
            if interrupted.is_set():
                cancellation = wait(node, handle.cancel_goal_async(), 15)
                print('Cancel request acknowledged:', bool(cancellation.goals_canceling))
                wait(node, future, 30)
                break
        response = future.result()
        print(f'status={response.status}: {response.result.message}')
        return 0 if response.result.success else 1
    finally:
        signal.signal(signal.SIGINT, previous)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
