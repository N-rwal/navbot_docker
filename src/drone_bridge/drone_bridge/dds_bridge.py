import time

import rclpy
from ardupilot_msgs.msg import Status
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# ArduPilot Copter GUIDED mode number.
GUIDED = 4


def clamp(value, limit):
    return max(-limit, min(limit, value))


class DdsBridge(Node):
    def __init__(self):
        super().__init__('dds_bridge')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('status_topic', '/ap/status')
        self.declare_parameter('setpoint_topic', '/ap/cmd_vel')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('max_vx', 0.5)
        self.declare_parameter('max_vy', 0.5)
        self.declare_parameter('max_yaw_rate', 0.8)
        self.declare_parameter('require_guided', True)
        self.declare_parameter('guided_mode', GUIDED)

        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.status_topic = self.get_parameter('status_topic').value
        self.setpoint_topic = self.get_parameter('setpoint_topic').value
        self.rate = float(self.get_parameter('rate').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)
        self.require_guided = bool(self.get_parameter('require_guided').value)
        self.guided_mode = int(self.get_parameter('guided_mode').value)

        self.status = None
        self.cmd = None
        self.last_cmd = 0.0
        self.active = False

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cmd_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(Twist, self.cmd_vel_topic, self.cmd_cb, 10)
        self.create_subscription(Status, self.status_topic, self.status_cb, status_qos)
        self.publisher = self.create_publisher(TwistStamped, self.setpoint_topic, cmd_qos)
        self.timer = self.create_timer(1.0 / self.rate, self.timer_cb)

        self.get_logger().info(
            'dds_bridge: %s -> %s at %.0f Hz' % (
                self.cmd_vel_topic, self.setpoint_topic, self.rate))

    def cmd_cb(self, msg):
        self.cmd = msg
        self.last_cmd = time.monotonic()

    def status_cb(self, msg):
        self.status = msg

    def timer_cb(self):
        if self.status is None:
            return

        ready = bool(self.status.armed)
        if self.require_guided:
            ready = ready and self.status.mode == self.guided_mode

        if not ready:
            if self.active:
                self.get_logger().info(
                    'bridge inactive (armed=%s mode=%s)' % (
                        self.status.armed, self.status.mode))
                self.active = False
            return

        if not self.active:
            self.get_logger().info('bridge active (armed, GUIDED)')
            self.active = True

        now = time.monotonic()
        fresh = self.cmd is not None and (now - self.last_cmd) <= self.cmd_timeout
        vx = 0.0
        vy = 0.0
        yaw_rate = 0.0
        if fresh:
            # ROS body frame: x forward, y left, yaw CCW positive.
            vx = clamp(self.cmd.linear.x, self.max_vx)
            vy = clamp(self.cmd.linear.y, self.max_vy)
            yaw_rate = clamp(self.cmd.angular.z, self.max_yaw_rate)

        sp = TwistStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'base_link'
        sp.twist.linear.x = vx
        sp.twist.linear.y = vy
        sp.twist.linear.z = 0.0
        sp.twist.angular.z = yaw_rate
        self.publisher.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    node = DdsBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
