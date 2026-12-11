"""Observe actual ROS streams and TF; never fabricates simulator measurements."""
import math
import time
from collections import Counter

from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class BridgeCheck(Node):
    def __init__(self):
        super().__init__('check_bridge')
        scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.declare_parameter('duration', 10.0)
        self.declare_parameter('require_map', False)
        self.declare_parameter('simulation_clock', True)
        self.declare_parameter('require_motion', False)
        self.counts = Counter()
        self.clock_values = []
        self.scan = self.odom = None
        self.first_position = None
        self.moved = False
        self.errors = set()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

    def on_clock(self, msg):
        value = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.clock_values and value < self.clock_values[-1]:
            self.errors.add('/clock moved backwards; restart all consumers after reset')
        self.clock_values.append(value)
        self.counts['clock'] += 1

    def on_scan(self, msg):
        self.scan = msg
        self.counts['scan'] += 1
        if not msg.header.frame_id or msg.angle_increment <= 0 or len(msg.ranges) < 2:
            self.errors.add('Invalid LaserScan geometry/frame')
        if not (math.isfinite(msg.range_min) and math.isfinite(msg.range_max)
                and 0 <= msg.range_min < msg.range_max):
            self.errors.add('Invalid LaserScan range bounds')
        finite = [v for v in msg.ranges if math.isfinite(v)]
        if not finite or any(v < msg.range_min or v > msg.range_max for v in finite):
            self.errors.add('No valid finite returns or out-of-range LaserScan returns')

    def on_odom(self, msg):
        self.odom = msg
        self.counts['odom'] += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_link':
            self.errors.add('Odometry must use odom -> base_link')
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            self.errors.add('Nonfinite odometry')
        if not math.isclose(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w, 1, abs_tol=0.02):
            self.errors.add('Invalid odometry quaternion')
        if self.first_position is None:
            self.first_position = (p.x, p.y)
        self.moved |= math.hypot(p.x-self.first_position[0], p.y-self.first_position[1]) > 0.05

    def validate(self, elapsed):
        simulated = self.get_parameter('simulation_clock').value
        if simulated and (len(self.clock_values) < 2 or self.clock_values[-1] <= self.clock_values[0]):
            self.errors.add('No advancing simulation clock')
        for key, minimum in [('scan', 5), ('odom', 5)]:
            if self.counts[key] < max(2, elapsed * minimum * 0.5):
                self.errors.add(f'Insufficient {key} samples: {self.counts[key]}')
        if self.scan and self.odom:
            for msg in (self.scan, self.odom):
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if simulated:
                    reference = self.clock_values[-1] if self.clock_values else 0.0
                else:
                    reference = self.get_clock().now().nanoseconds * 1e-9
                if abs(reference - stamp) > 1.0:
                    self.errors.add('Sensor timestamp is not aligned with the selected clock within 1 s')
            odom = Time.from_msg(self.odom.header.stamp)
            recent = Time(nanoseconds=max(0, odom.nanoseconds - 200_000_000))
            transforms = [('odom', 'base_link', recent),
                          ('base_link', self.scan.header.frame_id, Time())]
            if self.get_parameter('require_map').value:
                transforms.append(('map', 'odom', recent))
            for target, source, stamp in transforms:
                if not self.buffer.can_transform(target, source, stamp):
                    self.errors.add(f'Missing TF at sensor timestamp: {target} <- {source}')
        if self.get_parameter('require_motion').value and not self.moved:
            self.errors.add('No translation greater than 5 cm observed')
        for error in sorted(self.errors):
            self.get_logger().error(error)
        self.get_logger().info(f'Observed samples={dict(self.counts)}, motion={self.moved}; '
                               f'{"FAIL" if self.errors else "PASS"}')
        return not self.errors


def main(args=None):
    rclpy.init(args=args)
    node = BridgeCheck()
    start = time.monotonic()
    duration = float(node.get_parameter('duration').value)
    try:
        if duration <= 0:
            raise ValueError('duration must be positive')
        while time.monotonic() - start < duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        passed = node.validate(time.monotonic() - start)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if passed else 1)
