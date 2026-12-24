#!/usr/bin/env python3
"""Keep the Lite3 UDP link to the motion host alive.

The motion host expects a periodic simple command; without it the perception
host is considered disconnected and the link drops. Reproduces the old
`heartbeat` node from lite3_ws (2 Hz, cmd_code 0x21040001).
"""

import rclpy
from rclpy.node import Node

from transfer_interfaces.msg import MotionSimpleCMD

HEARTBEAT_CODE = 0x21040001


class HeartbeatNode(Node):
    def __init__(self):
        super().__init__('heartbeat')

        self.declare_parameter('rate', 2.0)
        self.declare_parameter('cmd_code', HEARTBEAT_CODE)

        rate = float(self.get_parameter('rate').value)
        self._cmd_code = int(self.get_parameter('cmd_code').value)

        self._pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', 10)
        self._timer = self.create_timer(1.0 / max(rate, 0.1), self._tick)
        self.get_logger().info(
            f'Heartbeat started at {rate:.1f} Hz (code 0x{self._cmd_code:08X})')

    def _tick(self):
        msg = MotionSimpleCMD()
        msg.cmd_code = self._cmd_code
        msg.size = 0
        msg.type = 0
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HeartbeatNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
