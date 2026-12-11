"""ROS adapter for frontier exploration and manual/autonomous command selection."""

from math import atan2, cos, sin
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .frontiers import frontier_goal


def yaw_of(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Explorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.clearance = self.declare_parameter('frontier_clearance', 0.55).value
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.velocity = self.create_publisher(Twist, '/cmd_vel_mapping', 1)
        self.status = self.create_publisher(String, '/exploration/status', 1)
        self.create_subscription(OccupancyGrid, '/map', self.receive_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/robot/motion_status', self.receive_motion, 1)
        self.create_subscription(Twist, '/cmd_vel_explore', self.autonomous_command, 1)
        self.create_subscription(Twist, '/cmd_vel_teleop', self.manual_command, 1)
        self.create_service(Trigger, '/exploration/start', self.start)
        self.create_service(Trigger, '/exploration/stop', self.stop)
        self.inhibit = self.create_client(Trigger, '/robot/inhibit_motion')
        self.grid = None
        self.enabled = self.faulted = False
        self.motion = ('', 0.0)
        self.request = self.goal = self.result = None
        self.goal_at = self.cancel_at = self.retry_at = 0.0
        self.excluded = []
        self.empty_since = None
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.25, self.tick, clock=self.wall_clock)

    def report(self, message):
        self.status.publish(String(data=message))
        self.get_logger().info(message)

    def receive_map(self, grid):
        if grid.header.frame_id == 'map':
            self.grid = grid

    def receive_motion(self, msg):
        self.motion = msg.data, monotonic()

    def motion_ready(self):
        state, received = self.motion
        return state == 'ready' and monotonic() - received <= 0.5

    def autonomous_command(self, msg):
        if self.enabled and not self.faulted and self.goal is not None and self.motion_ready():
            self.velocity.publish(msg)

    def manual_command(self, msg):
        if not (self.enabled or self.faulted or self.request is not None or self.goal is not None):
            self.velocity.publish(msg)

    def start(self, _request, response):
        if self.enabled:
            response.success, response.message = True, 'Exploração já está ativa.'
        elif self.faulted or self.request is not None or self.goal is not None:
            response.message = 'Aguarde o término confirmado da navegação anterior.'
        elif self.grid is None or not self.nav.server_is_ready():
            response.message = 'Aguarde o primeiro mapa e a ativação do Nav2.'
        elif not self.motion_ready():
            response.message = 'Habilite o movimento antes de iniciar a exploração.'
        else:
            self.velocity.publish(Twist())
            self.excluded.clear()
            self.empty_since = None
            self.retry_at = monotonic()
            self.enabled = True
            response.success, response.message = True, 'Exploração por fronteiras iniciada.'
            self.report(response.message)
        return response

    def stop(self, _request, response):
        self.halt()
        response.success = not self.faulted
        response.message = ('Parada solicitada. Aguarde o cancelamento para usar o teclado.'
                            if self.goal is not None or self.request is not None else
                            'Exploração desativada.')
        if self.faulted:
            response.message = 'Término incerto. Verifique a base e reinicie a sessão.'
        return response

    def halt(self):
        self.enabled = False
        self.velocity.publish(Twist())
        if self.goal is not None and self.cancel_at == 0.0:
            self.goal.cancel_goal_async()
            self.cancel_at = monotonic()

    def fault(self, message):
        self.halt()
        self.faulted = True
        if self.inhibit.service_is_ready():
            self.inhibit.call_async(Trigger.Request())
        self.report(message)

    def tick(self):
        if self.faulted:
            return
        now = monotonic()
        if self.enabled and not self.motion_ready():
            self.halt()
            self.report('Exploração interrompida pelo bloqueio de movimento.')
        if self.request is not None:
            if not self.request.done():
                if now - self.goal_at > 8.0:
                    self.fault('Nav2 não confirmou o recebimento da meta.')
                return
            future, self.request = self.request, None
            try:
                self.goal = future.result()
            except Exception as error:
                self.fault(f'Falha ao despachar meta de exploração: {error}')
                return
            if self.goal.accepted:
                self.result = self.goal.get_result_async()
                if not self.enabled:
                    self.halt()
            else:
                self.goal = None
                self.retry_at = now + 2.5
                self.report('Meta de fronteira recusada pelo Nav2.')
        if self.result is not None:
            if not self.result.done():
                if self.cancel_at and now - self.cancel_at > 8.0:
                    self.fault('Nav2 não confirmou o cancelamento. Movimento bloqueado.')
                elif now - self.goal_at > 150.0 and not self.cancel_at:
                    self.halt()
                    self.report('Tempo limite da meta atingido. Exploração interrompida.')
                return
            try:
                terminal = self.result.result().status
            except Exception as error:
                self.fault(f'Falha ao receber o resultado do Nav2: {error}')
                return
            if terminal not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                GoalStatus.STATUS_CANCELED):
                self.fault(f'Nav2 devolveu um estado sem término confirmado: {terminal}.')
                return
            self.goal = self.result = None
            self.cancel_at = 0.0
            self.retry_at = now + 2.5  # Let SLAM publish its next occupancy grid.
            if terminal == GoalStatus.STATUS_SUCCEEDED:
                self.report('Fronteira alcançada. Aguardando atualização do mapa.')
            elif self.enabled:
                self.report('Meta sem sucesso. Buscando outra fronteira.')
        if self.enabled and now >= self.retry_at:
            self.select_goal(now)

    def select_goal(self, now):
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            self.retry_at = now + 1.0
            return
        info = self.grid.info
        origin = info.origin
        point = frontier_goal(self.grid.data, info.width, info.height, info.resolution,
                              (origin.position.x, origin.position.y, yaw_of(origin.orientation)),
                              (transform.translation.x, transform.translation.y), self.clearance,
                              self.excluded)
        if point is None:
            if self.empty_since is None:
                self.empty_since = now
            if now - self.empty_since >= 6:
                self.halt()
                self.report('Sem nova fronteira alcançável nesta rodada. Use v para salvar o mapa.')
            self.retry_at = now + 1.0
            return
        self.empty_since = None
        x, y, yaw = point
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = sin(yaw / 2), cos(yaw / 2)
        self.excluded.append((x, y))
        self.goal_at = now
        self.request = self.nav.send_goal_async(goal)
        self.report(f'Explorando fronteira em ({x:.2f}, {y:.2f}).')


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
