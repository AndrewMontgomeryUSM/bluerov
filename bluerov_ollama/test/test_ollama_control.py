from concurrent.futures import Future
import json
from types import SimpleNamespace

from bluerov_interfaces.msg import StateLocation
from bluerov_interfaces.srv import SetRLAction
from nav_msgs.msg import Odometry
import pytest
import rclpy
from std_msgs.msg import Bool

from bluerov_ollama import ollama_Sub_control as control


@pytest.fixture
def nodes(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr(control, 'monotonic', lambda: clock[0])
    rclpy.init()
    control.position = control.heading = control.collision = None
    control.last_location_time = control.last_collision_time = None
    control.state_revision = 0
    control.visited.clear()
    control.collisions.clear()
    state = control.bluerov_state_subscriber()
    collision = control.bluerov_collision_subscriber()
    command = control.bluerov_command_publisher()
    requests = []
    futures = []

    def call_async(request):
        requests.append(list(request.action))
        future = Future()
        futures.append(future)
        return future

    command.action_client = SimpleNamespace(service_is_ready=lambda: True, call_async=call_async)
    yield state, collision, command, requests, futures, clock
    for node in (state, collision, command):
        node.destroy_node()
    rclpy.shutdown()


def observe(state, collision, hit=False):
    location = StateLocation()
    location.point.x = 2.0
    location.point.y = 3.0
    location.heading = 4
    state.pos_subber(location)
    collision.col_subber(Bool(data=hit))


def odom(x=0.0, speed=0.0):
    msg = Odometry()
    msg.pose.pose.position.x = x
    msg.pose.pose.orientation.w = 1.0
    msg.twist.twist.linear.x = speed
    return msg


def ready(nodes, hit=False):
    state, collision, command, _, _, clock = nodes
    observe(state, collision, hit)
    command.odom_callback(odom())
    clock[0] += 1.1
    observe(state, collision, hit)
    command.odom_callback(odom())


def set_response(command, content):
    command.client = SimpleNamespace(
        chat=lambda **kwargs: SimpleNamespace(message=SimpleNamespace(content=content)))


def test_observations_and_valid_action(nodes):
    state, collision, command, requests, _, _ = nodes
    command.publish_command()
    assert not requests
    ready(nodes, hit=True)
    calls = []

    def chat(**kwargs):
        calls.append(kwargs)
        return SimpleNamespace(message=SimpleNamespace(
            content=json.dumps({'forward': -1, 'left': 0, 'yaw_left': 1})))

    command.client = SimpleNamespace(chat=chat)
    command.publish_command()
    assert requests == [[-1, 0, 1]]
    assert control.visited == [(2.0, 3.0)]
    assert control.collisions == [(2.0, 3.0)]
    assert 'heading: 4' in calls[0]['messages'][0]['content']
    assert 'collision status: True' in calls[0]['messages'][0]['content']


@pytest.mark.parametrize('content', [
    'not json',
    '{"forward": true, "left": 0, "yaw_left": 1}',
    '{"forward": 2, "left": 0, "yaw_left": 1}',
    '{"forward": 1, "left": 0}',
])
def test_invalid_action_is_not_sent(nodes, content):
    _, _, command, requests, _, _ = nodes
    ready(nodes)
    set_response(command, content)
    command.publish_command()
    assert not requests


def test_state_change_during_request_discards_action(nodes):
    _, collision, command, requests, _, _ = nodes
    ready(nodes)

    def chat(**kwargs):
        collision.col_subber(Bool(data=True))
        collision.col_subber(Bool(data=False))
        return SimpleNamespace(message=SimpleNamespace(
            content='{"forward": 1, "left": 0, "yaw_left": 0}'))

    command.client = SimpleNamespace(chat=chat)
    command.publish_command()
    assert not requests
    assert control.collisions == [(2.0, 3.0)]


def test_motion_during_model_request_discards_action(nodes):
    _, _, command, requests, _, _ = nodes
    ready(nodes)

    def chat(**kwargs):
        command.odom_callback(odom(speed=0.1))
        return SimpleNamespace(message=SimpleNamespace(
            content='{"forward": 1, "left": 0, "yaw_left": 0}'))

    command.client = SimpleNamespace(chat=chat)
    command.publish_command()
    assert not requests


def test_waits_for_acknowledged_goal_and_continuous_stop(nodes):
    state, collision, command, requests, futures, clock = nodes
    ready(nodes)
    set_response(command, '{"forward": 1, "left": 0, "yaw_left": 0}')
    command.publish_command()
    assert len(requests) == 1
    command.publish_command()
    assert len(requests) == 1
    response = SetRLAction.Response()
    response.accepted = True
    response.goal.pose.position.x = 1.0
    response.goal.pose.orientation.w = 1.0
    futures[0].set_result(response)
    command.publish_command()
    command.odom_callback(odom())  # Stationary, but not at the goal.
    clock[0] += 1.2
    observe(state, collision)
    command.odom_callback(odom())
    command.publish_command()
    assert len(requests) == 1
    command.odom_callback(odom(x=1.0, speed=0.1))
    command.publish_command()
    assert len(requests) == 1
    command.odom_callback(odom(x=1.0))
    clock[0] += 0.9
    observe(state, collision)
    command.odom_callback(odom(x=1.0))
    command.publish_command()
    assert len(requests) == 1
    clock[0] += 0.2
    observe(state, collision)
    command.odom_callback(odom(x=1.0))
    command.publish_command()
    assert len(requests) == 2


def test_stale_odometry_and_rejected_action_stop_commands(nodes):
    state, collision, command, requests, futures, clock = nodes
    ready(nodes)
    set_response(command, '{"forward": 1, "left": 0, "yaw_left": 0}')
    clock[0] += 2.1
    observe(state, collision)
    command.publish_command()
    assert not requests
    command.odom_callback(odom())
    clock[0] += 1.1
    observe(state, collision)
    command.odom_callback(odom())
    command.publish_command()
    assert len(requests) == 1
    response = SetRLAction.Response()
    response.accepted = False
    response.message = 'rejected'
    futures[0].set_result(response)
    command.publish_command()
    command.publish_command()
    assert command.failed and len(requests) == 1


def test_action_timeout_stops_commands(nodes):
    _, _, command, requests, _, clock = nodes
    ready(nodes)
    set_response(command, '{"forward": 1, "left": 0, "yaw_left": 0}')
    command.publish_command()
    clock[0] += control.ACTION_TIMEOUT
    command.publish_command()
    assert command.failed and len(requests) == 1
