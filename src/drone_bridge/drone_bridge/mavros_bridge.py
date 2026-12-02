import time

import rclpy
from geometry_msgs.msg import Twist
from mavros_msgs.msg import PositionTarget, State
from rclpy.node import Node

GUIDED = 'GUIDED'


def clamp(value, limit):
    return max(-limit, min(limit, value))


class MavrosBridge(Node):
    def __init__(self):
        super().__init__('mavros_bridge')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('setpoint_topic', '/mavros/setpoint_raw/local')
        self.declare_parameter('state_topic', '/mavros/state')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('max_vx', 0.5)
        self.declare_parameter('max_vy', 0.5)
        self.declare_parameter('max_yaw_rate', 0.8)
        self.declare_parameter('require_guided', True)

        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.setpoint_topic = self.get_parameter('setpoint_topic').value
        self.state_topic = self.get_parameter('state_topic').value
        self.rate = float(self.get_parameter('rate').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.max_vx = float(self.get_parameter('max_vx').value)
        self.max_vy = float(self.get_parameter('max_vy').value)
        self.max_yaw_rate = float(self.get_parameter('max_yaw_rate').value)
        self.require_guided = bool(self.get_parameter('require_guided').value)

        self.type_mask = (
            PositionTarget.IGNORE_PX
            | PositionTarget.IGNORE_PY
            | PositionTarget.IGNORE_PZ
            | PositionTarget.IGNORE_AFX
            | PositionTarget.IGNORE_AFY
            | PositionTarget.IGNORE_AFZ
            | PositionTarget.IGNORE_YAW
        )

        self.state = None
        self.cmd = None
        self.last_cmd = 0.0
        self.active = False

        self.create_subscription(Twist, self.cmd_vel_topic, self.cmd_cb, 10)
        self.create_subscription(State, self.state_topic, self.state_cb, 10)
        self.publisher = self.create_publisher(PositionTarget, self.setpoint_topic, 10)
        self.timer = self.create_timer(1.0 / self.rate, self.timer_cb)

        self.get_logger().info(
            'mavros_bridge: %s -> %s at %.0f Hz' % (
                self.cmd_vel_topic, self.setpoint_topic, self.rate))

    def cmd_cb(self, msg):
        self.cmd = msg
        self.last_cmd = time.monotonic()

    def state_cb(self, msg):
        self.state = msg

    def timer_cb(self):
        if self.state is None:
            return

        ready = self.state.connected and self.state.armed
        if self.require_guided:
            ready = ready and self.state.mode == GUIDED

        if not ready:
            if self.active:
                self.get_logger().info(
                    'bridge inactive (armed=%s mode=%s)' % (
                        self.state.armed, self.state.mode))
                self.active = False
            return

        if not self.active:
            self.get_logger().info('bridge active in GUIDED')
            self.active = True

        now = time.monotonic()
        fresh = self.cmd is not None and (now - self.last_cmd) <= self.cmd_timeout
        vx = 0.0
        vy = 0.0
        yaw_rate = 0.0
        if fresh:
            vx = clamp(self.cmd.linear.x, self.max_vx)
            vy = -clamp(self.cmd.linear.y, self.max_vy)
            yaw_rate = -clamp(self.cmd.angular.z, self.max_yaw_rate)

        sp = PositionTarget()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = 'base_link'
        sp.coordinate_frame = PositionTarget.FRAME_BODY_OFFSET_NED
        sp.type_mask = self.type_mask
        sp.velocity.x = vx
        sp.velocity.y = vy
        sp.velocity.z = 0.0
        sp.yaw_rate = yaw_rate
        self.publisher.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    node = MavrosBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
