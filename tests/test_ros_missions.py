"""ROS middleware integration with a deliberate Nav2 test double, NOT Isaac validation."""
import threading
import time
import pytest

rclpy = pytest.importorskip('rclpy', reason='ROS 2 is not installed')
pytest.importorskip('nav2_msgs.action', reason='Nav2 action definitions are not installed')
pytest.importorskip('robot_fabric_interfaces.action', reason='Build interfaces and source install/setup.bash')
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger
from robot_fabric_interfaces.action import Deliver
from robot_fabric_interfaces.srv import RegisterStation
from robot_fabric_missions.node import MissionServer
from robot_fabric_missions.core import State

pytestmark = pytest.mark.ros


def wait_until(predicate, timeout=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.02)
    raise AssertionError('ROS operation did not complete')


def result(future, timeout=8):
    wait_until(future.done, timeout)
    return future.result()


class FakeNav(Node):
    def __init__(self):
        super().__init__('test_nav2')
        self.mode = 'success'
        self.targets = []
        self.cancellations = 0
        self.server = ActionServer(self, NavigateToPose, 'navigate_to_pose', self.execute,
                                   callback_group=ReentrantCallbackGroup(),
                                   goal_callback=lambda _: GoalResponse.REJECT if self.mode == 'reject' else GoalResponse.ACCEPT,
                                   cancel_callback=lambda _: CancelResponse.REJECT if self.mode == 'refuse_cancel' else CancelResponse.ACCEPT)

    def execute(self, handle):
        self.targets.append(handle.request.pose)
        deadline = time.monotonic() + 15
        while self.mode in ('hold', 'refuse_cancel') and time.monotonic() < deadline:
            if handle.is_cancel_requested:
                self.cancellations += 1
                handle.canceled()
                return NavigateToPose.Result()
            time.sleep(.02)
        if self.mode == 'abort':
            handle.abort()
        else:
            handle.succeed()
        return NavigateToPose.Result()


@pytest.fixture
def system(tmp_path, request):
    rclpy.init()
    nav = FakeNav()
    server = MissionServer(parameter_overrides=[Parameter('stations_file', value=str(tmp_path / 'stations.json')),
                                                Parameter('response_timeout', value=2.0),
                                                Parameter('require_motion_gate', value=getattr(request, 'param', False))])
    client_node = Node('test_delivery_client')
    executor = MultiThreadedExecutor(num_threads=8)
    for node in (nav, server, client_node):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    action = ActionClient(client_node, Deliver, 'deliver')
    assert action.wait_for_server(timeout_sec=8)
    wait_until(server.nav.server_is_ready)
    register = client_node.create_client(RegisterStation, 'stations/register')
    assert register.wait_for_service(timeout_sec=5)
    for name, x in [('A', 1.), ('B', 4.)]:
        req = RegisterStation.Request(name=name)
        req.pose.header.frame_id = 'map'
        req.pose.pose.position.x = x
        req.pose.pose.orientation.w = 1.
        assert result(register.call_async(req)).success
    yield server, nav, client_node, action
    nav.mode = 'success'
    executor.shutdown(timeout_sec=5)
    thread.join(timeout=5)
    for node in (server, nav, client_node):
        node.destroy_node()
    rclpy.shutdown()


def confirm(node, name):
    client = node.create_client(Trigger, 'delivery/confirm_' + name)
    assert client.wait_for_service(timeout_sec=3)
    return result(client.call_async(Trigger.Request())).success


def test_delivery_through_ros_actions_and_services(system):
    server, nav, node, action = system
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    assert handle.accepted
    wait_until(lambda: server.mission.state == State.WAIT_PICKUP)
    assert not confirm(node, 'dropoff')
    assert confirm(node, 'pickup')
    wait_until(lambda: server.mission.state == State.WAIT_DROPOFF)
    assert confirm(node, 'dropoff')
    response = result(handle.get_result_async())
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.success
    assert [p.pose.position.x for p in nav.targets] == [1., 4.]
    assert all(p.header.frame_id == 'map' for p in nav.targets)


@pytest.mark.parametrize('source,destination', [('A', 'A'), ('unknown', 'B')])
def test_invalid_route_rejected(system, source, destination):
    *_, action = system
    assert not result(action.send_goal_async(Deliver.Goal(source=source, destination=destination))).accepted


def test_concurrent_goal_rejected_and_waiting_mission_cancelable(system):
    server, nav, node, action = system
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    wait_until(lambda: server.mission.state == State.WAIT_PICKUP)
    assert not result(action.send_goal_async(Deliver.Goal(source='B', destination='A'))).accepted
    assert result(handle.cancel_goal_async()).goals_canceling
    assert result(handle.get_result_async()).status == GoalStatus.STATUS_CANCELED
    wait_until(lambda: not server.busy)


def test_cancel_active_navigation_waits_for_nav2(system):
    server, nav, node, action = system
    nav.mode = 'hold'
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    wait_until(lambda: len(nav.targets) == 1)
    result(handle.cancel_goal_async())
    response = result(handle.get_result_async())
    assert response.status == GoalStatus.STATUS_CANCELED
    assert nav.cancellations == 1
    assert not server.uncertain


@pytest.mark.parametrize('mode', ['reject', 'abort'])
def test_nav_failure_propagates(system, mode):
    server, nav, node, action = system
    nav.mode = mode
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    response = result(handle.get_result_async())
    assert response.status == GoalStatus.STATUS_ABORTED
    assert not response.result.success
    assert server.mission.state == State.FAILED


def test_confirmation_timeout(system):
    server, nav, node, action = system
    server.set_parameters([Parameter('confirmation_timeout', value=.2)])
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    assert result(handle.get_result_async()).status == GoalStatus.STATUS_ABORTED


def test_navigation_timeout_cancels_nav2(system):
    server, nav, node, action = system
    server.set_parameters([Parameter('navigation_timeout', value=.2)])
    nav.mode = 'hold'
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    assert result(handle.get_result_async()).status == GoalStatus.STATUS_ABORTED
    assert nav.cancellations == 1
    assert not server.uncertain


def test_nonplanar_station_is_rejected(system):
    server, nav, node, action = system
    client = node.create_client(RegisterStation, 'stations/register')
    req = RegisterStation.Request(name='bad')
    req.pose.header.frame_id = 'odom'
    req.pose.pose.orientation.w = 1.
    assert not result(client.call_async(req)).success
    assert 'bad' not in server.store.stations


def test_unconfirmed_nav_termination_blocks_further_missions(system):
    server, nav, node, action = system
    server.set_parameters([Parameter('navigation_timeout', value=.2),
                           Parameter('response_timeout', value=.3)])
    nav.mode = 'refuse_cancel'
    handle = result(action.send_goal_async(Deliver.Goal(source='A', destination='B')))
    assert result(handle.get_result_async()).status == GoalStatus.STATUS_ABORTED
    assert server.uncertain
    assert not result(action.send_goal_async(Deliver.Goal(source='A', destination='B'))).accepted
    nav.mode = 'success'  # Release test double; does not clear the server interlock.


@pytest.mark.parametrize('system', [True], indirect=True)
def test_motion_loss_cancels_active_navigation_and_rejects_next_delivery(system):
    server, nav, node, action = system
    nav.mode = 'hold'
    request = Deliver.Goal(source='A', destination='B')
    assert not result(action.send_goal_async(request)).accepted

    state = String(data='ready')
    publisher = node.create_publisher(String, '/robot/motion_status', 1)
    timer = node.create_timer(0.05, lambda: publisher.publish(state))
    try:
        wait_until(lambda: not server.motion_problem())
        handle = result(action.send_goal_async(request))
        assert handle.accepted
        wait_until(lambda: len(nav.targets) == 1)
        state = String(data='blocked: scan unavailable')
        response = result(handle.get_result_async())
        assert response.status == GoalStatus.STATUS_ABORTED
        assert nav.cancellations == 1
        assert not result(action.send_goal_async(request)).accepted
    finally:
        node.destroy_timer(timer)
