import math
from numbers import Integral
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic
from uuid import uuid4

from bluerov_interfaces.msg import StateLocation
from bluerov_interfaces.srv import SetRLAction
from nav_msgs.msg import Odometry
import psutil
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Int8MultiArray

from keras.layers import Dense, Activation
from keras.models import Sequential, load_model
from keras.optimizers import Adam
import numpy as np

### Limits Action Space to six, eliminating combinations of commands running together
ACTIONS = [
    (1, 0, 0),   # forward
    (-1, 0, 0),  # backward
    (0, 1, 0),   # left
    (0, -1, 0),  # right
    (0, 0, 1),   # turn left
    (0, 0, -1),  # turn right
]


# Copilot-assisted: verify the restarted vehicle has settled at the spawn pose.
def at_settled_spawn(odom):
    pose = odom.pose.pose
    twist = odom.twist.twist
    p, q = pose.position, pose.orientation
    velocity = twist.linear
    rotation = twist.angular
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
              velocity.x, velocity.y, velocity.z, rotation.x, rotation.y, rotation.z)
    if not all(math.isfinite(value) for value in values):
        return False
    norm = math.hypot(q.x, q.y, q.z, q.w)
    return (
        norm > 1e-9
        and math.dist((p.x, p.y, p.z), (1.0, 0.0, -1.5)) <= 0.05
        and abs(q.w / norm) >= math.cos(0.05)
        and math.hypot(velocity.x, velocity.y, velocity.z) <= 0.01
        and math.hypot(rotation.x, rotation.y, rotation.z) <= 0.01
    )


def at_settled_goal(odom, goal):
    pose = odom.pose.pose
    twist = odom.twist.twist
    p, q = pose.position, pose.orientation
    target, target_q = goal.pose.position, goal.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
              target.x, target.y, target.z, target_q.x, target_q.y, target_q.z, target_q.w,
              twist.linear.x, twist.linear.y, twist.linear.z,
              twist.angular.x, twist.angular.y, twist.angular.z)
    if not all(math.isfinite(value) for value in values):
        return False
    norm = math.hypot(q.x, q.y, q.z, q.w)
    target_norm = math.hypot(target_q.x, target_q.y, target_q.z, target_q.w)
    if norm < 1e-9 or target_norm < 1e-9:
        return False
    dot = abs((q.x * target_q.x + q.y * target_q.y + q.z * target_q.z
               + q.w * target_q.w) / (norm * target_norm))
    angle = 2.0 * math.acos(min(1.0, dot))
    return (
        math.dist((p.x, p.y, p.z), (target.x, target.y, target.z)) <= 0.12
        and angle <= 0.12
        and math.hypot(twist.linear.x, twist.linear.y, twist.linear.z) <= 0.04
        and math.hypot(twist.angular.x, twist.angular.y, twist.angular.z) <= 0.04
    )


def environment_children(session_id):
    """Find processes in the private session created for this environment."""
    children = []
    for process in psutil.process_iter():
        try:
            if process.pid != session_id and os.getsid(process.pid) == session_id:
                children.append(process)
        except (ProcessLookupError, psutil.NoSuchProcess):
            continue
    return children


### Credit: https://github.com/philtabor/Youtube-Code-Repository/blob/master/ReinforcementLearning/DeepQLearning/simple_dqn_keras.py
class ReplayBuffer(object):
    def __init__(self, max_size, input_shape, n_actions, discrete=False):
        self.mem_size = max_size
        self.mem_cntr = 0
        self.discrete = discrete
        self.state_memory = np.zeros((self.mem_size, input_shape))
        self.new_state_memory = np.zeros((self.mem_size, input_shape))
        dtype = np.int8 if self.discrete else np.float32
        self.action_memory = np.zeros((self.mem_size, n_actions), dtype=dtype)
        self.reward_memory = np.zeros(self.mem_size)
        self.terminal_memory = np.zeros(self.mem_size, dtype=np.float32)

    def store_transition(self, state, action, reward, state_, done):
        index = self.mem_cntr % self.mem_size
        self.state_memory[index] = state
        self.new_state_memory[index] = state_
        # store one hot encoding of actions, if appropriate
        if self.discrete:
            actions = np.zeros(self.action_memory.shape[1])
            actions[action] = 1.0
            self.action_memory[index] = actions
        else:
            self.action_memory[index] = action
        self.reward_memory[index] = reward
        self.terminal_memory[index] = 1 - done
        self.mem_cntr += 1

    def sample_buffer(self, batch_size):
        max_mem = min(self.mem_cntr, self.mem_size)
        batch = np.random.choice(max_mem, batch_size)

        states = self.state_memory[batch]
        actions = self.action_memory[batch]
        rewards = self.reward_memory[batch]
        states_ = self.new_state_memory[batch]
        terminal = self.terminal_memory[batch]

        return states, actions, rewards, states_, terminal

def build_dqn(lr, n_actions, input_dims, fc1_dims, fc2_dims):
    model = Sequential([
                Dense(fc1_dims, input_shape=(input_dims,)),
                Activation('relu'),
                Dense(fc2_dims),
                Activation('relu'),
                Dense(n_actions)])

    model.compile(optimizer=Adam(learning_rate=lr), loss='mse')

    return model

### DQN Agent
class Agent(object):
    def __init__(self, alpha, gamma, n_actions, epsilon, batch_size,
                 input_dims, epsilon_dec=0.996,  epsilon_end=0.01,
                 mem_size=1000000, fname='dqn_model.h5'):
        self.action_space = [i for i in range(n_actions)]
        self.gamma = gamma
        self.epsilon = epsilon
        self.epsilon_dec = epsilon_dec
        self.epsilon_min = epsilon_end
        self.batch_size = batch_size
        self.model_file = fname
        self.memory = ReplayBuffer(mem_size, input_dims, n_actions,
                                   discrete=True)
        self.q_eval = build_dqn(alpha, n_actions, input_dims, 256, 256)

    def remember(self, state, action, reward, new_state, done):
        self.memory.store_transition(state, action, reward, new_state, done)

    def choose_action(self, state):
        state = state[np.newaxis, :]
        rand = np.random.random()
        if rand < self.epsilon:
            action = np.random.choice(self.action_space)
        else:
            actions = self.q_eval.predict(state)
            action = np.argmax(actions)

        return action

    def learn(self):
        if self.memory.mem_cntr > self.batch_size:
            state, action, reward, new_state, done = \
                                          self.memory.sample_buffer(self.batch_size)

            action_values = np.array(self.action_space, dtype=np.int8)
            action_indices = np.dot(action, action_values)

            q_eval = self.q_eval.predict(state)

            q_next = self.q_eval.predict(new_state)

            q_target = q_eval.copy()

            batch_index = np.arange(self.batch_size, dtype=np.int32)

            q_target[batch_index, action_indices] = reward + \
                                  self.gamma*np.max(q_next, axis=1)*done

            _ = self.q_eval.fit(state, q_target, verbose=0)

            self.epsilon = self.epsilon*self.epsilon_dec if self.epsilon > \
                           self.epsilon_min else self.epsilon_min

    def save_model(self):
        self.q_eval.save(self.model_file)

    def load_model(self):
        self.q_eval = load_model(self.model_file)

### ROS 2 Node
class RLAgent(Node):

    def __init__(self):
        super().__init__('rl_agent')
        self.declare_parameter('managed_environment', False)
        self.declare_parameter('world', '')
        self.declare_parameter('train', False)
        self.declare_parameter('demonstrate', False)
        self.declare_parameter('episodes', 3)
        self.declare_parameter('max_steps_per_episode', 10)
        self.declare_parameter('action_timeout_sec', 90.0)
        self.declare_parameter('batch_size', 64)
        self.declare_parameter('model_path', '')
        self.state_location = None
        self.collision_detected = None
        self.collision_current = None
        self.last_collision_time = None
        self.last_location_time = None
        self.visited = set()
        self.step_cells = set()
        self.episode_active = False
        self.step_active = False
        self.step_observation_gap = False
        self.environment_process = None
        self.environment_partition = f'bluerov_training_{uuid4().hex}'
        self.odom = None
        self.last_odom_time = None
        self.record_experience = True

        self.action_publisher = self.create_publisher(Int8MultiArray, '/rl_command', 10)
        self.action_client = self.create_client(SetRLAction, '/bluerov2/rl_action')
        self.create_observation_subscriptions()
        batch_size = self.get_parameter('batch_size').value
        if batch_size <= 0:
            raise ValueError('batch_size must be positive')
        self.agent = Agent(alpha=0.0005, gamma=0.99, n_actions=len(ACTIONS),
                           epsilon=1.0, batch_size=batch_size, input_dims=3)

    def create_observation_subscriptions(self):
        self.collision_subscription = self.create_subscription(
            Bool, '/bluerov2/collision', self.collision_callback, 10)
        self.location_subscription = self.create_subscription(
            StateLocation, '/state_location', self.location_callback, 10)
        self.odom_subscription = self.create_subscription(
            Odometry, '/bluerov2/odom', self.odom_callback, 10)

    def odom_callback(self, msg):
        self.odom = msg
        self.last_odom_time = monotonic()

    def stop_environment(self):
        """Stop the environment process owned by this agent."""
        process = self.environment_process
        if process is None:
            return
        children = environment_children(process.pid)
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                self.get_logger().warning('Environment launch did not stop; sending SIGTERM')
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.get_logger().error('Environment launch did not terminate; sending SIGKILL')
                    process.kill()
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired as exc:
                        raise RuntimeError('Environment launch could not be stopped') from exc
        for child in children:
            try:
                child.terminate()
            except psutil.NoSuchProcess:
                continue
        _, alive = psutil.wait_procs(children, timeout=5)
        for child in alive:
            try:
                child.kill()
            except psutil.NoSuchProcess:
                continue
        _, alive = psutil.wait_procs(alive, timeout=5)
        if alive:
            raise RuntimeError(
                f'Environment processes did not exit: {[child.pid for child in alive]}')
        self.environment_process = None

    def reset_episode(self, world=None, timeout_sec=120.0, camera=True):
        """Restart the headless environment and wait for a settled, clear spawn.

        Call from the training thread, not from a ROS callback or while this
        node is being spun by another executor.
        """
        if self.step_active:
            raise RuntimeError('Finish the active step before resetting the environment')
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError('timeout_sec must be positive and finite')
        if world is not None:
            world = Path(world).expanduser().resolve(strict=True)
            if not world.is_file():
                raise ValueError(f'World is not a file: {world}')

        self.episode_active = False
        self.stop_environment()
        for subscription in (self.collision_subscription, self.location_subscription,
                             self.odom_subscription):
            self.destroy_subscription(subscription)
        self.state_location = self.collision_detected = self.collision_current = None
        self.last_collision_time = self.last_location_time = self.last_odom_time = None
        self.odom = None
        self.visited.clear()
        self.step_cells.clear()
        self.create_observation_subscriptions()

        topics = ('/bluerov2/collision', '/state_location', '/bluerov2/odom')
        if any(self.get_publishers_info_by_topic(topic) for topic in topics):
            raise RuntimeError(
                'Existing environment publishers detected; stop them or use an isolated ROS domain')
        command = ['ros2', 'launch', 'bluerov_rl', 'training_environment_launch.py']
        if world is not None:
            command.append(f'world:={world}')
        if not camera:
            command.append('camera:=false')
        environment = os.environ.copy()
        environment['IGN_PARTITION'] = self.environment_partition
        self.get_logger().info(f'Using Gazebo partition {self.environment_partition}')
        self.environment_process = subprocess.Popen(
            command, env=environment, start_new_session=True)
        try:
            return self.wait_for_settled_spawn(timeout_sec, self.environment_process)
        except BaseException:
            self.stop_environment()
            raise

    def wait_for_settled_spawn(self, timeout_sec=120.0, process=None):
        """Wait for the simulator to provide a fresh, settled starting state."""
        deadline = monotonic() + timeout_sec
        settled_since = None
        while monotonic() < deadline:
            if process is not None and process.poll() is not None:
                raise RuntimeError(f'Environment launch exited with code {process.returncode}')
            rclpy.spin_once(self, timeout_sec=0.1)
            now = monotonic()
            if self.collision_detected:
                raise RuntimeError('Collision detected while starting the environment')
            fresh = all(timestamp is not None and now - timestamp <= 1.0 for timestamp in (
                self.last_collision_time, self.last_location_time, self.last_odom_time))
            location = self.state_location
            ready = (fresh and self.collision_current is False and location is not None
                     and (location.point.x, location.point.y, location.heading) == (1.0, 0.0, 0)
                     and self.odom is not None and at_settled_spawn(self.odom))
            if not ready:
                settled_since = None
            elif settled_since is None:
                settled_since = now
            elif now - settled_since >= 1.0:
                self.start_episode()
                self.get_logger().info('Environment ready at the starting state')
                return self.state_location
        raise TimeoutError('Timed out waiting for a settled, collision-free spawn')

    def collision_callback(self, msg):
        now = monotonic()
        if (self.step_active and self.last_collision_time is not None
                and now - self.last_collision_time > 2.0):
            self.step_observation_gap = True
            self.get_logger().error('Collision observations interrupted during the step')
        self.last_collision_time = now
        self.collision_current = msg.data
        if msg.data:
            self.collision_detected = True
        elif self.collision_detected is None:
            self.collision_detected = False

    def location_callback(self, msg):
        now = monotonic()
        if (self.step_active and self.last_location_time is not None
                and now - self.last_location_time > 2.0):
            self.step_observation_gap = True
            self.get_logger().error('Location observations interrupted during the step')
        self.last_location_time = now
        self.state_location = msg
        if self.step_active and self.collision_detected is False:
            self.step_cells.add((msg.point.x, msg.point.y, msg.point.z))

    def require_fresh_observations(self):
        now = monotonic()
        if self.last_collision_time is None or now - self.last_collision_time > 2.0:
            raise RuntimeError('No recent collision status')
        if self.last_location_time is None or now - self.last_location_time > 2.0:
            raise RuntimeError('No recent state location')

    def start_episode(self):
        """Start bookkeeping after the caller resets the environment."""
        if self.step_active:
            raise RuntimeError('Cannot start an episode while a step is active')
        self.require_fresh_observations()
        if self.collision_current is not False:
            raise RuntimeError('Cannot start an episode while the sub is in contact')
        point = self.state_location.point
        self.visited = {(point.x, point.y, point.z)}
        self.step_cells.clear()
        self.collision_detected = False
        self.episode_active = True

    def start_step(self):
        """Begin tracking cells before the caller publishes an action."""
        if not self.episode_active or self.step_active:
            raise RuntimeError('Start an episode and finish the active step first')
        self.require_fresh_observations()
        if self.collision_detected is not False or self.collision_current is not False:
            raise RuntimeError('Cannot start a step after a collision')
        self.step_cells.clear()
        self.step_observation_gap = False
        self.step_active = True

    def finish_step(self, state, action_index, next_state):
        """Record one settled or collision-terminated transition."""
        if not self.step_active:
            raise RuntimeError('No active step to finish')
        if (isinstance(action_index, bool) or not isinstance(action_index, Integral)
                or not 0 <= action_index < len(ACTIONS)):
            raise ValueError('Action index must identify one of the six actions')
        state = np.asarray(state, dtype=np.float32)
        next_state = np.asarray(next_state, dtype=np.float32)
        if (state.shape != (3,) or next_state.shape != (3,)
                or not np.all(np.isfinite(state)) or not np.all(np.isfinite(next_state))):
            raise ValueError('States must contain three finite values: x, y, and heading')

        if self.collision_detected:
            reward, done = -10.0, True
            new_cells = set()
        else:
            self.require_fresh_observations()
            if self.collision_detected is not False or self.step_observation_gap:
                raise RuntimeError('Cannot reward a step with missing observations')
            new_cells = self.step_cells - self.visited
            reward, done = float(len(new_cells)), False

        if self.record_experience:
            self.agent.remember(state, int(action_index), reward, next_state, done)
        self.visited.update(new_cells)
        self.step_cells.clear()
        self.step_active = False
        if done:
            self.episode_active = False
        return reward, done

    def publish_action(self, forward, left, yaw_left):
        action = (forward, left, yaw_left)
        if any(isinstance(value, bool) or not isinstance(value, Integral)
               or value not in (-1, 0, 1) for value in action):
            raise ValueError
        msg = Int8MultiArray()
        msg.data = [int(value) for value in action]
        self.action_publisher.publish(msg)

    def abort_step(self):
        """Discard an unconfirmed transition and prevent further episode steps."""
        self.step_active = False
        self.episode_active = False
        self.step_cells.clear()

    def current_state(self):
        self.require_fresh_observations()
        location = self.state_location
        return np.array([location.point.x, location.point.y, location.heading], dtype=np.float32)

    def spin_until_fresh(self, timeout_sec):
        after = monotonic()
        deadline = after + timeout_sec
        while monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.collision_detected:
                raise RuntimeError('Collision detected between training steps')
            timestamps = (self.last_location_time, self.last_collision_time, self.last_odom_time)
            if all(timestamp is not None and timestamp > after for timestamp in timestamps):
                return
        raise TimeoutError('Timed out waiting for fresh training observations')

    def execute_training_step(self, action_index, timeout_sec):
        """Execute one acknowledged action and store its verified transition."""
        if (isinstance(action_index, bool) or not isinstance(action_index, Integral)
                or not 0 <= action_index < len(ACTIONS)):
            raise ValueError('Action index must identify one of the six actions')
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError('timeout_sec must be positive and finite')
        state = self.current_state()
        self.start_step()
        deadline = monotonic() + timeout_sec
        try:
            while not self.action_client.service_is_ready():
                if monotonic() >= deadline:
                    raise TimeoutError('Timed out waiting for the RL action service')
                rclpy.spin_once(self, timeout_sec=0.1)
                self.require_fresh_observations()
                if self.collision_detected:
                    raise RuntimeError('Collision occurred before action acceptance')
                if self.step_observation_gap:
                    raise RuntimeError('Training observations interrupted during the step')

            request = SetRLAction.Request()
            request.action = [int(value) for value in ACTIONS[action_index]]
            future = self.action_client.call_async(request)
            while not future.done():
                if monotonic() >= deadline:
                    raise TimeoutError('Timed out waiting for action acknowledgement')
                rclpy.spin_once(self, timeout_sec=0.1)
                self.require_fresh_observations()
                if self.step_observation_gap:
                    raise RuntimeError('Training observations interrupted during the step')
                if self.collision_detected:
                    raise RuntimeError('Collision occurred before action acknowledgement')
            response = future.result()
            if response is None or not response.accepted:
                reason = response.message if response is not None else 'empty response'
                raise RuntimeError(f'RL action rejected: {reason}')
            goal = response.goal
            settled_since = None
            while monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.1)
                self.require_fresh_observations()
                if self.step_observation_gap:
                    raise RuntimeError('Training observations interrupted during the step')
                if self.collision_detected:
                    next_state = self.current_state()
                    return self.finish_step(state, action_index, next_state)
                now = monotonic()
                if (self.odom is None or self.last_odom_time is None
                        or now - self.last_odom_time > 2.0):
                    raise RuntimeError('No recent odometry during the training step')
                if not at_settled_goal(self.odom, goal):
                    settled_since = None
                elif settled_since is None:
                    settled_since = now
                elif (now - settled_since >= 1.0
                      and self.last_location_time > settled_since
                      and self.last_odom_time > settled_since):
                    next_state = self.current_state()
                    return self.finish_step(state, action_index, next_state)
            raise TimeoutError('Timed out waiting for the RL action to settle')
        except BaseException:
            self.abort_step()
            raise

    def train(self, episodes, max_steps, action_timeout, world=None, model_path=''):
        """Run bounded episodes, retaining the DQN and replay buffer across resets."""
        if episodes <= 0 or max_steps <= 0:
            raise ValueError('episodes and max_steps_per_episode must be positive')
        if not math.isfinite(action_timeout) or action_timeout <= 0:
            raise ValueError('action_timeout_sec must be positive and finite')
        model = Path(model_path).expanduser() if model_path else (
            Path.cwd() / f'dqn_training_{uuid4().hex}.keras')
        if model.suffix not in ('.keras', '.h5'):
            raise ValueError('model_path must end in .keras or .h5')
        if model.exists():
            raise FileExistsError(f'Refusing to overwrite an existing model: {model}')
        if not model.parent.is_dir():
            raise ValueError(f'Model directory does not exist: {model.parent}')
        self.agent.model_file = str(model)
        for episode in range(1, episodes + 1):
            self.reset_episode(world=world, camera=False)
            total_reward = 0.0
            for step in range(1, max_steps + 1):
                self.spin_until_fresh(timeout_sec=10.0)
                state = self.current_state()
                action_index = self.agent.choose_action(state)
                reward, done = self.execute_training_step(action_index, action_timeout)
                total_reward += reward
                self.agent.learn()
                self.get_logger().info(
                    f'Episode {episode}/{episodes}, step {step}/{max_steps}: '
                    f'action={action_index}, reward={reward:.1f}, collision={done}, '
                    f'epsilon={self.agent.epsilon:.4f}, replay={self.agent.memory.mem_cntr}')
                if done:
                    break
            self.agent.save_model()
            self.get_logger().info(
                f'Episode {episode}/{episodes} complete: steps={step}, '
                f'reward={total_reward:.1f}, model={model}')

    def demonstrate(self, model_path, max_steps, action_timeout):
        """Run a saved policy without exploration, learning, or checkpoints."""
        if not model_path:
            raise ValueError('A saved model_path is required for demonstration')
        model = Path(model_path).expanduser().resolve(strict=True)
        if not model.is_file():
            raise ValueError(f'Model is not a file: {model}')
        if max_steps <= 0 or not math.isfinite(action_timeout) or action_timeout <= 0:
            raise ValueError('max_steps and action_timeout must be positive')
        self.agent.model_file = str(model)
        self.agent.load_model()
        if (self.agent.q_eval.input_shape != (None, 3)
                or self.agent.q_eval.output_shape != (None, len(ACTIONS))):
            raise ValueError('Model must accept three state values and produce six action values')
        self.agent.epsilon = 0.0
        self.record_experience = False
        self.wait_for_settled_spawn()
        for step in range(1, max_steps + 1):
            self.spin_until_fresh(timeout_sec=10.0)
            action_index = self.agent.choose_action(self.current_state())
            reward, done = self.execute_training_step(action_index, action_timeout)
            self.get_logger().info(
                f'Demonstration step {step}/{max_steps}: '
                f'action={action_index}, reward={reward:.1f}, collision={done}')
            if done:
                break


def main(args=None):
    rclpy.init(args=args)
    node = RLAgent()
    try:
        world = node.get_parameter('world').value
        if node.get_parameter('train').value and node.get_parameter('demonstrate').value:
            raise ValueError('train and demonstrate cannot both be enabled')
        if node.get_parameter('train').value:
            node.train(
                episodes=node.get_parameter('episodes').value,
                max_steps=node.get_parameter('max_steps_per_episode').value,
                action_timeout=node.get_parameter('action_timeout_sec').value,
                world=world or None,
                model_path=node.get_parameter('model_path').value)
        elif node.get_parameter('demonstrate').value:
            node.demonstrate(
                model_path=node.get_parameter('model_path').value,
                max_steps=node.get_parameter('max_steps_per_episode').value,
                action_timeout=node.get_parameter('action_timeout_sec').value)
        elif node.get_parameter('managed_environment').value:
            node.reset_episode(world=world or None)
            rclpy.spin(node)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.stop_environment()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
