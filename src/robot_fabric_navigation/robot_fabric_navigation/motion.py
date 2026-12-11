"""Software motion inhibit and live input diagnostics for the ROS base contract."""
import math
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener


class MotionGate(Node):
    def __init__(self):
        super().__init__('motion_gate')
        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.require_map = self.declare_parameter('require_map', True).value
        self.forward = self.declare_parameter('max_forward', 0.2).value
        self.reverse = self.declare_parameter('max_reverse', 0.0).value
        self.yaw = self.declare_parameter('max_yaw_rate', 0.8).value
        self.command_sink = self.declare_parameter('command_sink', '').value
        self.enabled = False
        self.uncertain = False
        self.nonzero_at = 0.0
        self.reason = 'movimento bloqueado pelo operador'
        self.scan = self.odom = self.command = None
        self.scan_at = self.odom_at = self.command_at = 0.0
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.output = self.create_publisher(Twist, '/cmd_vel', 1)
        self.status = self.create_publisher(String, '/robot/motion_status', 1)
        self.create_subscription(LaserScan, self.scan_topic, self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_monitored', self.receive_command, 1)
        self.create_service(SetBool, '/robot/enable_motion', self.set_enabled)
        self.create_service(Trigger, '/robot/inhibit_motion', self.inhibit)
        names = ['collision_monitor', 'bt_navigator'] if self.require_map else ['collision_monitor', 'velocity_smoother']
        self.lifecycle = {name: self.create_client(GetState, f'/{name}/get_state') for name in names}
        self.active_at = {}
        self.pending = {}
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.create_timer(0.4, self.check_lifecycle, clock=self.wall_clock)

    def check_lifecycle(self):
        now = monotonic()
        for name, client in self.lifecycle.items():
            if not client.service_is_ready():
                self.active_at.pop(name, None)
                continue
            previous = self.pending.get(name)
            if previous is not None:
                future, start = previous
                if future.done():
                    response = future.result() if future.exception() is None else None
                    if response and response.current_state.id == State.PRIMARY_STATE_ACTIVE:
                        self.active_at[name] = now
                    else:
                        self.active_at.pop(name, None)
                elif now - start < 1:
                    continue
                else:
                    client.remove_pending_request(future)
            self.pending[name] = client.call_async(GetState.Request()), now

    def receive_scan(self, msg):
        self.scan, self.scan_at = msg, monotonic()

    def receive_odom(self, msg):
        self.odom, self.odom_at = msg, monotonic()

    def receive_command(self, msg):
        if msg.linear.x != 0.0 or msg.angular.z != 0.0:
            self.nonzero_at = monotonic()
        if self.enabled:
            self.command, self.command_at = msg, monotonic()

    def fresh(self, message, received):
        if message is None or monotonic() - received > 0.5:
            return False
        stamp = Time.from_msg(message.header.stamp, clock_type=self.get_clock().clock_type)
        age_ns = (self.get_clock().now() - stamp).nanoseconds
        return stamp.nanoseconds > 0 and -100_000_000 <= age_ns <= 500_000_000

    def input_problem(self):
        if not self.fresh(self.scan, self.scan_at):
            return f'{self.scan_topic} ausente ou atrasado'
        scan = self.scan
        if (not scan.header.frame_id or len(scan.ranges) < 2 or
                not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0 or
                not 0 <= scan.range_min < scan.range_max < float('inf') or
                not any(scan.range_min <= value <= scan.range_max or value == float('inf')
                        for value in scan.ranges)):
            return f'{self.scan_topic} inválido'
        if not self.fresh(self.odom, self.odom_at):
            return '/odom ausente ou atrasado'
        odom = self.odom
        p, q, twist = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist
        if (odom.header.frame_id != 'odom' or odom.child_frame_id != 'base_link' or
                not all(math.isfinite(v) for v in (
                    p.x, p.y, p.z, q.x, q.y, q.z, q.w, twist.linear.x, twist.angular.z)) or
                not math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1.0, abs_tol=0.02)):
            return '/odom inválida ou com referenciais incompatíveis'
        odom_time = Time.from_msg(odom.header.stamp)
        if odom_time.nanoseconds <= 200_000_000:
            return 'Aguardando histórico de odometria'
        recent = odom_time - Duration(seconds=0.2)
        if not self.tf.can_transform('odom', 'base_link', recent):
            return 'TF odom/base_link indisponível ou atrasada'
        if not self.tf.can_transform('base_link', scan.header.frame_id, Time()):
            return 'TF base_link/LiDAR indisponível'
        if self.require_map:
            # Query at a recent sensor time so a latched, stale map/odom transform is insufficient.
            if not self.tf.can_transform('map', 'odom', recent):
                return 'localização map/odom indisponível; confira a pose inicial no RViz'
        for name in self.lifecycle:
            if monotonic() - self.active_at.get(name, 0.0) > 1.3:
                return f'{name} fora do estado ativo'
        if self.count_publishers('/cmd_vel') != 1:
            return '/cmd_vel deve ter somente o publicador do motion_gate'
        subscribers = [
            info for info in self.get_subscriptions_info_by_topic('/cmd_vel')
            if info.topic_type == 'geometry_msgs/msg/Twist'
        ]
        if self.command_sink:
            names = {item.node_namespace.rstrip('/') + '/' + item.node_name for item in subscribers}
            if self.command_sink not in names:
                return f'{self.command_sink} sem assinatura em /cmd_vel'
        elif not subscribers:
            return 'driver ou bridge sem assinatura em /cmd_vel'
        if self.count_publishers('/cmd_vel_monitored') != 1:
            return 'Collision Monitor indisponível ou duplicado'
        return ''

    def inhibit(self, request, response):
        self.uncertain = True
        self.enabled = False
        self.command = None
        self.reason = 'término da navegação incerto; verifique a base e reinicie a sessão'
        self.output.publish(Twist())
        self.get_logger().error(self.reason)
        response.success, response.message = True, self.reason
        return response

    def set_enabled(self, req, response):
        if req.data and self.enabled:
            response.success, response.message = True, 'Movimento já habilitado'
            return response
        if self.uncertain:
            response.success, response.message = not req.data, self.reason
            return response
        previous = self.reason
        self.enabled = False
        self.command = None
        problem = self.input_problem() if req.data else ''
        if req.data and not problem:
            twist = self.odom.twist.twist
            if (monotonic() - self.nonzero_at < 0.8 or
                    abs(twist.linear.x) >= 0.02 or abs(twist.angular.z) >= 0.03):
                problem = 'aguarde a base parar e os comandos anteriores expirarem'
        self.enabled = req.data and not problem
        self.reason = problem or ('' if self.enabled else 'movimento bloqueado pelo operador')
        if previous != self.reason or self.enabled:
            self.get_logger().info(self.reason or 'Movimento habilitado pelo operador')
        if not self.enabled:
            self.output.publish(Twist())
        response.success = not problem
        response.message = self.reason or 'Movimento habilitado'
        return response

    def tick(self):
        problem = self.input_problem()
        if self.enabled and problem:
            self.enabled = False
            self.command = None
            self.reason = problem
            self.get_logger().error(f'Movimento bloqueado: {problem}')
        velocity = Twist()
        if self.enabled and self.command is not None and monotonic() - self.command_at <= 0.25:
            x, z = self.command.linear.x, self.command.angular.z
            if math.isfinite(x) and math.isfinite(z):
                velocity.linear.x = min(self.forward, max(-self.reverse, x))
                velocity.angular.z = min(self.yaw, max(-self.yaw, z))
        self.output.publish(velocity)
        status = 'ready' if self.enabled else f'blocked: {self.reason if self.uncertain else problem or self.reason}'
        self.status.publish(String(data=status))


def main(args=None):
    rclpy.init(args=args)
    node = MotionGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
