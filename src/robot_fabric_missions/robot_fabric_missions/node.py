"""Single delivery server. Navigation remains behind the standard Nav2 action."""
import math
from pathlib import Path
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_fabric_interfaces.action import Deliver
from robot_fabric_interfaces.srv import ListStations, RegisterStation
from .core import Mission, State, Station, StationStore


class Canceled(Exception):
    pass


def pose_for(station, stamp):
    pose = PoseStamped()
    pose.header.frame_id = station.frame
    pose.header.stamp = stamp
    pose.pose.position.x, pose.pose.position.y = station.x, station.y
    pose.pose.orientation.z = math.sin(station.yaw / 2)
    pose.pose.orientation.w = math.cos(station.yaw / 2)
    return pose


class MissionServer(Node):
    def __init__(self, **kwargs):
        super().__init__('mission_server', **kwargs)
        self.declare_parameter('stations_file', str(Path.home() / '.robot_fabric/stations.json'))
        self.declare_parameter('navigation_timeout', 300.0)
        self.declare_parameter('confirmation_timeout', 300.0)
        self.declare_parameter('response_timeout', 10.0)
        self.require_motion = self.declare_parameter('require_motion_gate', False).value
        self.motion_status, self.motion_at = 'sem diagnóstico da base', 0.0
        for name in ('navigation_timeout', 'confirmation_timeout', 'response_timeout'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be positive')
        self.store = StationStore(self.get_parameter('stations_file').value)
        self.lock = threading.RLock()
        self.busy = False
        self.uncertain = False
        self.mission = None
        self.confirmed = threading.Event()
        self.nav_goal = None
        self.nav_result = None
        self.pending_send = None
        self.group = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.group)
        if self.require_motion:
            self.inhibit = self.create_client(Trigger, '/robot/inhibit_motion', callback_group=self.group)
            self.create_subscription(String, '/robot/motion_status', self.receive_motion_status, 1,
                                     callback_group=self.group)
        self.status = self.create_publisher(String, 'delivery/status', 10)
        self.create_service(RegisterStation, 'stations/register', self.register, callback_group=self.group)
        self.create_service(ListStations, 'stations/list', self.list_stations, callback_group=self.group)
        self.create_service(Trigger, 'delivery/confirm_pickup', self.confirm_pickup, callback_group=self.group)
        self.create_service(Trigger, 'delivery/confirm_dropoff', self.confirm_dropoff, callback_group=self.group)
        self.server = ActionServer(self, Deliver, 'deliver', execute_callback=self.execute,
                                   goal_callback=self.accept, cancel_callback=self.cancel,
                                   callback_group=self.group)

    def receive_motion_status(self, message):
        with self.lock:
            self.motion_status, self.motion_at = message.data, time.monotonic()

    def motion_problem(self):
        with self.lock:
            if not self.require_motion:
                return ''
            if time.monotonic() - self.motion_at > 0.5:
                return 'Sem diagnóstico recente da base'
            return '' if self.motion_status == 'ready' else self.motion_status

    def register(self, req, response):
        try:
            p, q = req.pose.pose.position, req.pose.pose.orientation
            vals = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if not all(math.isfinite(v) for v in vals):
                raise ValueError('Pose must be finite')
            if abs(p.z) > 0.001 or abs(q.x) > 0.001 or abs(q.y) > 0.001:
                raise ValueError('Only planar map poses are supported')
            if not math.isclose(q.z*q.z + q.w*q.w, 1.0, abs_tol=0.01):
                raise ValueError('Quaternion must be normalized')
            station = Station(req.name, p.x, p.y, 2*math.atan2(q.z, q.w), req.pose.header.frame_id)
            with self.lock:
                if self.busy:
                    raise ValueError('Encerre a entrega antes de editar uma estação')
                self.store.register(station)
            response.success, response.message = True, 'Station persisted'
        except (ValueError, OSError) as exc:
            response.success, response.message = False, str(exc)
        return response

    def list_stations(self, req, response):
        with self.lock:
            stations = sorted(self.store.stations.values(), key=lambda s: s.name)
        response.names = [s.name for s in stations]
        response.poses = [pose_for(s, self.get_clock().now().to_msg()) for s in stations]
        return response

    def accept(self, request):
        with self.lock:
            if self.busy or self.uncertain or self.motion_problem() or not self.nav.server_is_ready():
                return GoalResponse.REJECT
            try:
                self.mission = Mission(*self.store.route(request.source, request.destination))
            except ValueError:
                return GoalResponse.REJECT
            self.busy = True  # Reserve before scheduling execute; competing goals cannot race.
            return GoalResponse.ACCEPT

    def cancel(self, handle):
        with self.lock:
            if not self.busy or self.mission.state == State.SUCCEEDED:
                return CancelResponse.REJECT
            return CancelResponse.ACCEPT

    def confirm_pickup(self, req, response):
        return self.confirm(State.WAIT_PICKUP, response)

    def confirm_dropoff(self, req, response):
        return self.confirm(State.WAIT_DROPOFF, response)

    def confirm(self, expected, response):
        with self.lock:
            response.success = bool(self.busy and self.mission.state == expected
                                    and not self.confirmed.is_set())
            response.message = 'Confirmed' if response.success else 'No matching confirmation pending'
            if response.success:
                self.confirmed.set()
        return response

    def report(self, handle, distance=-1.0):
        with self.lock:
            state = self.mission.state.value
        self.status.publish(String(data=state))
        feedback = Deliver.Feedback(state=state, distance_remaining=float(distance))
        handle.publish_feedback(feedback)

    def wait_future(self, future, timeout, handle=None):
        # Wall time deadlines remain bounded when simulation /clock is paused.
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        deadline = time.monotonic() + timeout
        while not done.wait(0.05):
            if not rclpy.ok():
                raise RuntimeError('ROS shutdown')
            if handle is not None and handle.is_cancel_requested:
                raise Canceled()
            if handle is not None:
                problem = self.motion_problem()
                if problem:
                    raise RuntimeError(f'Movimento interrompido: {problem}')
            if time.monotonic() >= deadline:
                raise TimeoutError('ROS action response timed out')
        return future.result()

    def stop_navigation(self):
        timeout = float(self.get_parameter('response_timeout').value)
        if self.pending_send is not None:
            self.nav_goal = self.wait_future(self.pending_send, timeout)
            self.pending_send = None
            if self.nav_goal.accepted:
                self.nav_result = self.nav_goal.get_result_async()
        if self.nav_goal is not None and self.nav_goal.accepted:
            if not self.nav_result.done():
                self.wait_future(self.nav_goal.cancel_goal_async(), timeout)
                self.wait_future(self.nav_result, timeout)
            result = self.nav_result.result()
            if result.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                                     GoalStatus.STATUS_ABORTED):
                raise RuntimeError('Nav2 goal termination is unknown')
        self.nav_goal = self.nav_result = None

    def navigate(self, handle):
        problem = self.motion_problem()
        if problem:
            raise RuntimeError(f'Movimento bloqueado: {problem}')
        target = self.mission.target
        goal = NavigateToPose.Goal(pose=pose_for(target, self.get_clock().now().to_msg()))
        def feedback(msg):
            self.report(handle, msg.feedback.distance_remaining)
        self.pending_send = self.nav.send_goal_async(goal, feedback_callback=feedback)
        # Do not abandon a send request: cancellation must settle its resulting goal.
        self.nav_goal = self.wait_future(self.pending_send, float(self.get_parameter('response_timeout').value))
        self.pending_send = None
        if not self.nav_goal.accepted:
            self.nav_goal = None
            raise RuntimeError('Nav2 rejected navigation goal')
        self.nav_result = self.nav_goal.get_result_async()
        if handle.is_cancel_requested:
            raise Canceled()
        response = self.wait_future(self.nav_result, float(self.get_parameter('navigation_timeout').value), handle)
        self.nav_goal = self.nav_result = None
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            detail = getattr(response.result, 'error_msg', '')
            raise RuntimeError(f'Nav2 encerrou com estado {response.status}. {detail}'.strip())

    def execute(self, handle):
        result = Deliver.Result()
        try:
            for _ in range(2):
                if handle.is_cancel_requested:
                    raise Canceled()
                self.report(handle)
                self.navigate(handle)
                with self.lock:
                    self.confirmed.clear()
                    self.mission.arrived()
                self.report(handle)
                deadline = time.monotonic() + float(self.get_parameter('confirmation_timeout').value)
                while not self.confirmed.wait(0.05):
                    if handle.is_cancel_requested:
                        raise Canceled()
                    problem = self.motion_problem()
                    if problem:
                        raise RuntimeError(f'Entrega interrompida: {problem}')
                    if time.monotonic() >= deadline or not rclpy.ok():
                        raise TimeoutError('Load confirmation timed out or ROS stopped')
                if handle.is_cancel_requested:
                    raise Canceled()
                with self.lock:
                    self.mission.confirm()
            handle.succeed()
            result.success, result.message = True, 'Entrega confirmada pelo operador'
        except Exception as exc:
            canceled = isinstance(exc, Canceled)
            try:
                self.stop_navigation()
            except Exception as stop_error:
                # Do not permit another mission while an old goal may still move the robot.
                with self.lock:
                    self.uncertain = True
                if self.require_motion:
                    self.inhibit.call_async(Trigger.Request())
                self.get_logger().error(f'Nav2 termination not confirmed: {stop_error}; restart after checking robot')
            with self.lock:
                self.mission.finish(State.CANCELED if canceled and not self.uncertain else State.FAILED)
            if canceled and not self.uncertain:
                handle.canceled()
            else:
                handle.abort()
            detail = str(exc) or 'Entrega cancelada'
            if self.uncertain:
                detail += '. Término da navegação sem confirmação. Bloqueie o movimento e verifique a base.'
            result.success, result.message = False, detail
        finally:
            self.report(handle)
            with self.lock:
                self.busy = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MissionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
