import importlib.util
import math
from pathlib import Path
import signal
import sys
from types import ModuleType
from unittest.mock import Mock

from bluerov_interfaces.msg import StateLocation
from bluerov_interfaces.srv import SetRLAction
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from std_msgs.msg import Bool


@pytest.fixture
def node_and_clock(monkeypatch):
    keras = ModuleType('keras')
    layers = ModuleType('keras.layers')
    layers.Dense = Mock()
    layers.Activation = Mock()
    models = ModuleType('keras.models')
    models.Sequential = Mock()
    models.load_model = Mock()
    optimizers = ModuleType('keras.optimizers')
    optimizers.Adam = Mock()
    for name, module in (
            ('keras', keras), ('keras.layers', layers),
            ('keras.models', models), ('keras.optimizers', optimizers)):
        monkeypatch.setitem(sys.modules, name, module)

    path = Path(__file__).parents[1] / 'bluerov_agent' / 'rl_agent.py'
    spec = importlib.util.spec_from_file_location('reward_test_agent', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Agent', Mock())
    clock = [100.0]
    monkeypatch.setattr(module, 'monotonic', lambda: clock[0])

    rclpy.init()
    node = module.RLAgent()
    try:
        yield node, clock
    finally:
        node.destroy_node()
        rclpy.shutdown()


def location(x, y):
    msg = StateLocation()
    msg.point.x = float(x)
    msg.point.y = float(y)
    msg.point.z = -1.5
    return msg


def prepare_episode(node):
    node.collision_callback(Bool(data=False))
    node.location_callback(location(1, 0))
    node.start_episode()


def test_new_cells_are_rewarded_once_per_episode(node_and_clock):
    node, _ = node_and_clock
    prepare_episode(node)
    node.start_step()
    for x in (1, 2, 2, 3):
        node.location_callback(location(x, 0))
    reward, done = node.finish_step([1, 0, 0], 0, [3, 0, 0])
    assert (reward, done) == (2.0, False)
    args = node.agent.remember.call_args.args
    np.testing.assert_array_equal(args[0], [1, 0, 0])
    assert args[1:3] == (0, 2.0)
    np.testing.assert_array_equal(args[3], [3, 0, 0])
    assert args[4] is False
    node.start_step()
    node.location_callback(location(2, 0))
    assert node.finish_step([3, 0, 0], 1, [2, 0, 0]) == (0.0, False)


def test_collision_latches_and_ends_episode_without_new_cell_reward(node_and_clock):
    node, _ = node_and_clock
    prepare_episode(node)
    node.start_step()
    node.location_callback(location(2, 0))
    node.collision_callback(Bool(data=True))
    node.collision_callback(Bool(data=False))
    assert node.finish_step([1, 0, 0], 0, [2, 0, 0]) == (-10.0, True)
    assert node.visited == {(1.0, 0.0, -1.5)}
    assert not node.episode_active
    with pytest.raises(RuntimeError, match='Start an episode'):
        node.start_step()
    node.start_episode()
    assert node.visited == {(2.0, 0.0, -1.5)}
    assert node.collision_detected is False


def test_stale_or_interrupted_observations_cannot_earn_reward(node_and_clock):
    node, clock = node_and_clock
    with pytest.raises(RuntimeError, match='collision'):
        node.start_episode()
    prepare_episode(node)
    node.start_step()
    clock[0] += 3.0
    node.collision_callback(Bool(data=False))
    node.location_callback(location(2, 0))
    with pytest.raises(RuntimeError, match='missing observations'):
        node.finish_step([1, 0, 0], 0, [2, 0, 0])
    node.agent.remember.assert_not_called()
    node.collision_callback(Bool(data=True))
    assert node.finish_step([1, 0, 0], 0, [2, 0, 0]) == (-10.0, True)


def test_cannot_start_during_contact_or_with_stale_location(node_and_clock):
    node, clock = node_and_clock
    node.collision_callback(Bool(data=True))
    node.location_callback(location(1, 0))
    with pytest.raises(RuntimeError, match='in contact'):
        node.start_episode()
    clock[0] += 3.0
    node.collision_callback(Bool(data=False))
    with pytest.raises(RuntimeError, match='state location'):
        node.start_episode()


def test_invalid_transition_does_not_consume_step(node_and_clock):
    node, _ = node_and_clock
    prepare_episode(node)
    node.start_step()
    node.location_callback(location(2, 0))
    with pytest.raises(ValueError, match='Action index'):
        node.finish_step([1, 0, 0], 6, [2, 0, 0])
    with pytest.raises(ValueError, match='three finite values'):
        node.finish_step([1, 0], 0, [2, 0, 0])
    assert node.step_active
    node.agent.remember.assert_not_called()
    assert node.finish_step([1, 0, 0], 0, [2, 0, 0]) == (1.0, False)


def settled_odom():
    msg = Odometry()
    msg.pose.pose.position.x = 1.0
    msg.pose.pose.position.z = -1.5
    msg.pose.pose.orientation.w = 1.0
    return msg


def test_reset_restarts_environment_and_preserves_agent(node_and_clock, monkeypatch):
    node, clock = node_and_clock
    monkeypatch.setenv('IGN_PARTITION', 'existing_simulator')
    prepare_episode(node)
    node.collision_callback(Bool(data=True))
    processes = [Mock(), Mock()]
    for process in processes:
        process.poll.return_value = None
    popen = Mock(side_effect=processes)
    monkeypatch.setattr(node.reset_episode.__globals__['subprocess'], 'Popen', popen)
    monkeypatch.setitem(node.reset_episode.__globals__, 'environment_children', lambda _: [])
    monkeypatch.setattr(node, 'get_publishers_info_by_topic', lambda _: [])

    def observe(*args, **kwargs):
        clock[0] += 0.25
        node.collision_callback(Bool(data=False))
        node.location_callback(location(1, 0))
        node.odom_callback(settled_odom())

    monkeypatch.setattr(rclpy, 'spin_once', observe)
    agent = node.agent
    assert node.reset_episode().point.x == 1
    assert node.episode_active and node.collision_detected is False
    assert node.visited == {(1.0, 0.0, -1.5)}
    node.reset_episode(camera=False)
    assert node.agent is agent
    processes[0].send_signal.assert_called_once_with(signal.SIGINT)
    assert popen.call_count == 2
    environments = [call.kwargs['env'] for call in popen.call_args_list]
    assert environments[0]['IGN_PARTITION'] == node.environment_partition
    assert environments[1]['IGN_PARTITION'] == node.environment_partition
    assert node.environment_partition != 'existing_simulator'
    assert 'camera:=false' in popen.call_args_list[1].args[0]
    node.stop_environment()
    processes[1].send_signal.assert_called_once_with(signal.SIGINT)


def test_reset_collision_stops_environment(node_and_clock, monkeypatch):
    node, clock = node_and_clock
    process = Mock()
    process.poll.return_value = None
    monkeypatch.setattr(node.reset_episode.__globals__['subprocess'], 'Popen', Mock(return_value=process))
    monkeypatch.setitem(node.reset_episode.__globals__, 'environment_children', lambda _: [])
    monkeypatch.setattr(node, 'get_publishers_info_by_topic', lambda _: [])

    def collide(*args, **kwargs):
        clock[0] += 0.25
        node.collision_callback(Bool(data=True))

    monkeypatch.setattr(rclpy, 'spin_once', collide)
    with pytest.raises(RuntimeError, match='Collision detected'):
        node.reset_episode()
    assert not node.episode_active
    process.send_signal.assert_called_once_with(signal.SIGINT)


def test_reset_timeout_cleans_up_without_starting_episode(node_and_clock, monkeypatch):
    node, clock = node_and_clock
    process = Mock()
    process.poll.return_value = None
    monkeypatch.setattr(node.reset_episode.__globals__['subprocess'], 'Popen', Mock(return_value=process))
    monkeypatch.setitem(node.reset_episode.__globals__, 'environment_children', lambda _: [])
    monkeypatch.setattr(node, 'get_publishers_info_by_topic', lambda _: [])

    def wait_without_messages(*args, **kwargs):
        clock[0] += 0.25

    monkeypatch.setattr(rclpy, 'spin_once', wait_without_messages)
    with pytest.raises(TimeoutError, match='settled, collision-free'):
        node.reset_episode(timeout_sec=0.5)
    assert not node.episode_active
    process.send_signal.assert_called_once_with(signal.SIGINT)


def test_reset_rejects_an_existing_environment(node_and_clock, monkeypatch):
    node, _ = node_and_clock
    popen = Mock()
    monkeypatch.setattr(node.reset_episode.__globals__['subprocess'], 'Popen', popen)
    monkeypatch.setattr(node, 'get_publishers_info_by_topic', lambda _: [Mock()])
    with pytest.raises(RuntimeError, match='Existing environment'):
        node.reset_episode()
    popen.assert_not_called()


def test_spawn_readiness_rejects_motion_rotation_and_invalid_values(node_and_clock):
    node, _ = node_and_clock
    check = node.reset_episode.__globals__['at_settled_spawn']
    odom = settled_odom()
    assert check(odom)
    odom.twist.twist.linear.x = 0.02
    assert not check(odom)
    odom.twist.twist.linear.x = 0.0
    odom.pose.pose.orientation.w = math.cos(0.1)
    odom.pose.pose.orientation.z = math.sin(0.1)
    assert not check(odom)
    odom.pose.pose.orientation.w = 1.0
    odom.pose.pose.orientation.z = 0.0
    odom.pose.pose.position.x = float('nan')
    assert not check(odom)


def action_response(accepted=True):
    response = SetRLAction.Response()
    response.accepted = accepted
    response.message = 'invalid pose'
    response.goal.pose.position.x = 2.0
    response.goal.pose.position.z = -1.5
    response.goal.pose.orientation.w = 1.0
    return response


def setup_action_client(node, response):
    future = Mock()
    future.done.return_value = True
    future.result.return_value = response
    client = Mock()
    client.service_is_ready.return_value = True
    client.call_async.return_value = future
    node.action_client = client
    return client


def test_training_step_waits_for_acknowledged_settled_goal(node_and_clock, monkeypatch):
    node, clock = node_and_clock
    prepare_episode(node)
    client = setup_action_client(node, action_response())

    def observe(*args, **kwargs):
        clock[0] += 0.3
        node.collision_callback(Bool(data=False))
        node.location_callback(location(2, 0))
        odom = settled_odom()
        odom.pose.pose.position.x = 2.0
        node.odom_callback(odom)

    monkeypatch.setattr(rclpy, 'spin_once', observe)
    assert node.execute_training_step(0, 5.0) == (1.0, False)
    assert list(client.call_async.call_args.args[0].action) == [1, 0, 0]
    assert not node.step_active
    node.agent.remember.assert_called_once()


def test_training_collision_records_terminal_transition(node_and_clock, monkeypatch):
    node, clock = node_and_clock
    prepare_episode(node)
    setup_action_client(node, action_response())

    def collide(*args, **kwargs):
        clock[0] += 0.1
        node.location_callback(location(2, 0))
        node.collision_callback(Bool(data=True))

    monkeypatch.setattr(rclpy, 'spin_once', collide)
    assert node.execute_training_step(0, 5.0) == (-10.0, True)
    assert not node.episode_active
    assert node.agent.remember.call_args.args[-1] is True


def test_collision_before_acknowledgement_is_not_attributed(node_and_clock, monkeypatch):
    node, clock = node_and_clock
    prepare_episode(node)
    client = setup_action_client(node, action_response())
    client.call_async.return_value.done.side_effect = [False, True]

    def collide(*args, **kwargs):
        clock[0] += 0.1
        node.collision_callback(Bool(data=True))

    monkeypatch.setattr(rclpy, 'spin_once', collide)
    with pytest.raises(RuntimeError, match='before action acknowledgement'):
        node.execute_training_step(0, 5.0)
    assert not node.step_active and not node.episode_active
    node.agent.remember.assert_not_called()


@pytest.mark.parametrize('rejected', [True, False])
def test_unconfirmed_training_step_is_discarded(node_and_clock, monkeypatch, rejected):
    node, clock = node_and_clock
    prepare_episode(node)
    setup_action_client(node, action_response(accepted=not rejected))

    def still_moving(*args, **kwargs):
        clock[0] += 0.3
        node.collision_callback(Bool(data=False))
        node.location_callback(location(1, 0))
        node.odom_callback(settled_odom())

    monkeypatch.setattr(rclpy, 'spin_once', still_moving)
    expected_error = RuntimeError if rejected else TimeoutError
    with pytest.raises(expected_error):
        node.execute_training_step(0, 1.0)
    assert not node.step_active and not node.episode_active
    node.agent.remember.assert_not_called()


def test_training_runs_three_episodes_and_saves(node_and_clock, monkeypatch, tmp_path):
    node, _ = node_and_clock
    monkeypatch.setattr(node, 'reset_episode', Mock())
    monkeypatch.setattr(node, 'spin_until_fresh', Mock())
    monkeypatch.setattr(node, 'current_state', Mock(return_value=np.array([1, 0, 0])))
    monkeypatch.setattr(node, 'execute_training_step', Mock(return_value=(1.0, False)))
    node.agent.choose_action.return_value = 0
    node.agent.epsilon = 1.0
    node.agent.memory.mem_cntr = 6
    path = tmp_path / 'model.keras'
    node.train(episodes=3, max_steps=2, action_timeout=10.0, model_path=str(path))
    assert node.reset_episode.call_count == 3
    node.reset_episode.assert_called_with(world=None, camera=False)
    assert node.execute_training_step.call_count == 6
    assert node.agent.learn.call_count == 6
    assert node.agent.save_model.call_count == 3


def test_training_refuses_to_overwrite_model(node_and_clock, tmp_path):
    node, _ = node_and_clock
    path = tmp_path / 'existing.keras'
    path.write_text('existing checkpoint')
    with pytest.raises(FileExistsError):
        node.train(episodes=3, max_steps=2, action_timeout=10.0, model_path=str(path))
    assert path.read_text() == 'existing checkpoint'


def test_demonstration_loads_policy_without_training(node_and_clock, monkeypatch, tmp_path):
    node, _ = node_and_clock
    model = tmp_path / 'model.keras'
    model.write_text('checkpoint')
    node.agent.q_eval.input_shape = (None, 3)
    node.agent.q_eval.output_shape = (None, 6)
    node.agent.choose_action.return_value = 2
    monkeypatch.setattr(node, 'wait_for_settled_spawn', Mock())
    monkeypatch.setattr(node, 'spin_until_fresh', Mock())
    monkeypatch.setattr(node, 'current_state', Mock(return_value=np.array([1, 0, 0])))
    monkeypatch.setattr(node, 'execute_training_step', Mock(return_value=(0.0, False)))
    node.demonstrate(str(model), 2, 10.0)
    node.agent.load_model.assert_called_once()
    assert node.agent.epsilon == 0.0
    assert node.record_experience is False
    assert node.execute_training_step.call_count == 2
    node.agent.learn.assert_not_called()
    node.agent.save_model.assert_not_called()


def test_demonstration_rejects_incompatible_model(node_and_clock, tmp_path):
    node, _ = node_and_clock
    model = tmp_path / 'model.keras'
    model.write_text('checkpoint')
    node.agent.q_eval.input_shape = (None, 4)
    node.agent.q_eval.output_shape = (None, 6)
    with pytest.raises(ValueError, match='three state values'):
        node.demonstrate(str(model), 2, 10.0)
