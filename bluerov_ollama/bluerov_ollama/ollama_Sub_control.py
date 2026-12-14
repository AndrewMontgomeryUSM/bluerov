##README: 
# This node uses Ollama to direct a BlueROV2 AUV in a Gazebo environment
# It subscribes to positional and collision data and publishes movement commands.
# It waits for the submarine to settle before requesting actions from Ollama.
# Ollama returns discrete movement commands for forward, lateral, and yaw motion.
# Ollama has some processing time associated with decisons as well

# To run this node, use:
# ros2 run bluerov_ollama ollama_control

import json
import math
from threading import Lock
from time import monotonic

from bluerov_interfaces.msg import StateLocation
from bluerov_interfaces.srv import SetRLAction
import httpx
from nav_msgs.msg import Odometry
from ollama import Client, ResponseError
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool


state_lock = Lock()
visited = []
collisions = []
position = None
heading = None
collision = None
state_revision = 0
last_location_time = None
last_collision_time = None

OBSERVATION_TIMEOUT = 2.0
SETTLE_DURATION = 0.1
ACTION_TIMEOUT = 90.0

ACTION_KEYS = ('forward', 'left', 'yaw_left')
ACTION_SCHEMA = {
    'type': 'object',
    'properties': {
        key: {'type': 'integer', 'enum': [-1, 0, 1]} for key in ACTION_KEYS
    },
    'required': list(ACTION_KEYS),
    'additionalProperties': False,
}

### Making sure submarine is settled before taking action
def is_settled(odom, goal=None):
    pose = odom.pose.pose
    twist = odom.twist.twist
    p, q = pose.position, pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
              twist.linear.x, twist.linear.y, twist.linear.z,
              twist.angular.x, twist.angular.y, twist.angular.z)
    if not all(math.isfinite(value) for value in values):
        return False
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if (norm < 1e-9 or math.hypot(twist.linear.x, twist.linear.y, twist.linear.z) > 0.04
            or math.hypot(twist.angular.x, twist.angular.y, twist.angular.z) > 0.04):
        return False
    if goal is None:
        return True
    target, target_q = goal.pose.position, goal.pose.orientation
    if not all(math.isfinite(value) for value in (
            target.x, target.y, target.z, target_q.x, target_q.y, target_q.z, target_q.w)):
        return False
    target_norm = math.hypot(target_q.x, target_q.y, target_q.z, target_q.w)
    if target_norm < 1e-9:
        return False
    dot = abs((q.x * target_q.x + q.y * target_q.y + q.z * target_q.z
               + q.w * target_q.w) / (norm * target_norm))
    angle = 2.0 * math.acos(min(1.0, dot))
    return math.dist((p.x, p.y, p.z), (target.x, target.y, target.z)) <= 0.12 and angle <= 0.12

### Subscribe to positional information of state x,y and heading
class bluerov_state_subscriber(Node):
    def __init__(self):
        super().__init__('bluerov_state_subscriber')
        self.x = None
        self.y = None
        self.sub = self.create_subscription(StateLocation, '/state_location', self.pos_subber, 10)

    def pos_subber(self, msg):
        global position, heading, state_revision, last_location_time
        with state_lock:
            last_location_time = monotonic()
            self.x = msg.point.x
            self.y = msg.point.y
            if position != (self.x, self.y) or heading != msg.heading:
                state_revision += 1
            position = (self.x, self.y)
            heading = msg.heading
            if position not in visited:
                visited.append(position)
            if collision and position not in collisions:
                collisions.append(position)
        self.get_logger().info(f"Position: {position}")

### Subscribe to collision information of the submarine (boolean value)
class bluerov_collision_subscriber(Node):
    def __init__(self):
        super().__init__('bluerov_collision_subscriber')
        self.collision = None
        self.sub = self.create_subscription(Bool, '/bluerov2/collision', self.col_subber, 10)

    def col_subber(self, msg):
        global collision, state_revision, last_collision_time
        with state_lock:
            last_collision_time = monotonic()
            self.collision = msg.data
            if collision != self.collision:
                state_revision += 1
            collision = self.collision
            if collision and position is not None and position not in collisions:
                collisions.append(position)
        self.get_logger().info(f"Collision: {self.collision}")

# This node publishes movement commands to the BlueROV2 RL action server.
# It also subscribes to odometry to monitor the submarine's motion and determine when it has settled.
class bluerov_command_publisher(Node):
    def __init__(self):
        super().__init__('rl_command')
        self.action_client = self.create_client(SetRLAction, '/bluerov2/rl_action')
        ### Initialize local Ollama client for chat-based command generation
        self.client = Client(host='http://127.0.0.1:11434', timeout=30.0)
        self.odom_group = ReentrantCallbackGroup()
        ### copilot suggested subscription setup for odometry information- not in my original concept
        self.odom_subscription = self.create_subscription(
            Odometry, '/bluerov2/odom', self.odom_callback, 10,
            callback_group=self.odom_group)
        self.last_odom_time = None
        self.settled_since = None
        self.action_future = None
        self.goal = None
        self.action_deadline = None
        self.failed = False
        self.timer = self.create_timer(1.0, self.publish_command)

    def odom_callback(self, msg):
        now = monotonic()
        with state_lock:
            if (self.last_odom_time is None
                    or now - self.last_odom_time > OBSERVATION_TIMEOUT):
                self.settled_since = None
            self.last_odom_time = now
            if self.action_future is not None or not is_settled(msg, self.goal):
                self.settled_since = None
            elif self.settled_since is None:
                self.settled_since = now

    def publish_command(self):
        with state_lock:
            now = monotonic()
            if self.failed:
                return
            if self.action_deadline is not None and now >= self.action_deadline:
                self.failed = True
                self.get_logger().error(
                    'Timed out waiting for action acknowledgement or settled goal; stopping commands')
                return
            if self.action_future is not None:
                if not self.action_future.done():
                    return
                error = self.action_future.exception()
                response = None if error else self.action_future.result()
                self.action_future = None
                if error or response is None or not response.accepted:
                    self.failed = True
                    reason = error or (response.message if response is not None else 'empty response')
                    self.get_logger().error(f'RL action failed or was rejected: {reason}')
                    return
                self.goal = response.goal
                self.settled_since = None
                self.get_logger().info('Ollama action accepted; waiting for the vehicle to settle')
                return
            if (position is None or collision is None or heading is None
                    or last_location_time is None or last_collision_time is None
                    or now - last_location_time > OBSERVATION_TIMEOUT
                    or now - last_collision_time > OBSERVATION_TIMEOUT):
                self.get_logger().warning(
                    'Waiting for fresh state and collision observations', throttle_duration_sec=5.0)
                return
            if (self.last_odom_time is None or now - self.last_odom_time > OBSERVATION_TIMEOUT
                    or self.settled_since is None
                    or self.last_odom_time - self.settled_since < SETTLE_DURATION):
                self.get_logger().warning(
                    'Waiting for the vehicle to settle at its goal', throttle_duration_sec=5.0)
                return
            if not self.action_client.service_is_ready():
                self.get_logger().warning(
                    'Waiting for the RL action service', throttle_duration_sec=5.0)
                return
            self.goal = None
            self.action_deadline = None
            revision = state_revision
            ### Changes to the prompt are made here.
            prompt = (
                "You are controlling a BlueROV2 in a 25m square environment. "
                f"Current position: {position}; collision status: {collision}; "
                f"heading: {heading} (0-7); visited coordinates: {visited}; "
                f"coordinates with collisions: {collisions}. "
                "Choose forward, left, and yaw_left commands. Each must be an integer "
                "from -1, 0, or 1. Yaw commands turn by 45 degrees. Do not issue any 0, 0, 0 action."
                "Return a JSON object with these three keys. Your goal is to visit "
                "all coordinates while minimizing collisions. DO NOT STOP AFTER A COLLISION; "
                "continue exploring and choose a non-zero action. Only affect one axis at a time."
            )

        try:
            response = self.client.chat(
                # The model used to generate movement commands.
                model='llama3.2',
                messages=[{'role': 'user', 'content': prompt}],
                format=ACTION_SCHEMA,
            )
            action = json.loads(response.message.content)
            if (not isinstance(action, dict) or set(action) != set(ACTION_KEYS)
                    or any(type(action[key]) is not int or action[key] not in (-1, 0, 1)
                           for key in ACTION_KEYS)):
                raise ValueError('expected forward, left and yaw_left integers from -1 to 1')
        except (httpx.HTTPError, ResponseError, ValueError, TypeError) as exc:
            self.get_logger().error(f'Ollama action failed: {exc}')
            return

        with state_lock:
            now = monotonic()
            if (revision != state_revision or last_location_time is None
                    or last_collision_time is None
                    or now - last_location_time > OBSERVATION_TIMEOUT
                    or now - last_collision_time > OBSERVATION_TIMEOUT
                    or self.last_odom_time is None
                    or now - self.last_odom_time > OBSERVATION_TIMEOUT
                    or self.settled_since is None
                    or self.last_odom_time - self.settled_since < SETTLE_DURATION):
                self.get_logger().warning(
                    'State or vehicle motion changed during Ollama request; discarding action')
                return
            request = SetRLAction.Request()
            request.action = [action[key] for key in ACTION_KEYS]
            self.action_future = self.action_client.call_async(request)
            self.action_deadline = now + ACTION_TIMEOUT
            self.settled_since = None
            self.get_logger().info(f'Sent Ollama action: {list(request.action)}')


def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=3)
    nodes = []
    try:
        nodes.append(bluerov_state_subscriber())
        nodes.append(bluerov_collision_subscriber())
        nodes.append(bluerov_command_publisher())
        for node in nodes:
            executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
