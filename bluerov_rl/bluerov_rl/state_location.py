import math

from bluerov_interfaces.msg import StateLocation as StateLocationMessage
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class StateLocation(Node):

    def __init__(self):
        super().__init__('state_location')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(StateLocationMessage, '/state_location', 10)
        self.last_time = None
        self.initial_yaw = None
        self.declare_parameter('limit_to_demo_pool', True)
        self.limit_to_demo_pool = self.get_parameter('limit_to_demo_pool').value
        self.timer = self.create_timer(0.1, self.publish_location)

    def publish_location(self):
        now = self.get_clock().now()
        if self.last_time is not None and now < self.last_time:
            self.tf_buffer.clear()
            self.get_logger().warning('Simulation time moved backwards; clearing location TF')
        self.last_time = now
        try:
            transform = self.tf_buffer.lookup_transform('world', 'bluerov2/base_link', Time())
        except TransformException as exc:
            self.get_logger().warning(
                f'State location waiting for current pose: {exc}', throttle_duration_sec=5.0)
            return

        age = (now - Time.from_msg(
            transform.header.stamp, clock_type=now.clock_type)).nanoseconds / 1e9
        if age < 0.0 or age > 1.0:
            self.get_logger().warning(
                f'State location cannot use current pose: transform age {age:.2f} s',
                throttle_duration_sec=5.0)
            return

        position = transform.transform.translation
        if not all(math.isfinite(value) for value in (position.x, position.y, position.z)):
            self.get_logger().error(
                'State location cannot use non-finite position', throttle_duration_sec=5.0)
            return
        if (self.limit_to_demo_pool
                and not (-0.5 <= position.x < 24.5 and -2.5 <= position.y < 22.5)):
            self.get_logger().warning(
                f'State location outside pool grid: x={position.x:.2f}, y={position.y:.2f}',
                throttle_duration_sec=5.0)
            return
        rotation = transform.transform.rotation
        norm = math.hypot(rotation.x, rotation.y, rotation.z, rotation.w)
        if not math.isfinite(norm) or norm < 1e-9:
            self.get_logger().error(
                'State location cannot use invalid orientation', throttle_duration_sec=5.0)
            return
        x, y, z, w = (component / norm for component in (
            rotation.x, rotation.y, rotation.z, rotation.w))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        if self.initial_yaw is None:
            self.initial_yaw = yaw
        clockwise_angle = (self.initial_yaw - yaw) % (2 * math.pi)
        heading = math.floor((clockwise_angle + math.pi / 8) / (math.pi / 4)) % 8

        message = StateLocationMessage()
        message.header.frame_id = 'world'
        message.header.stamp = transform.header.stamp
        message.point.x = float(math.floor(position.x + 0.5))
        message.point.y = float(math.floor(position.y + 2.5) - 2)
        message.point.z = -1.5
        message.heading = heading
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = StateLocation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.tf_listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()
