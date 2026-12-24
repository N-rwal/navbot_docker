#!/usr/bin/env python3
"""Put the Lite3 motion host into navigation mode once bring-up is up.

Publishes the same simple commands the old lite3_ws launch fired via
`ros2 topic pub --once`:
  * 0x21010C03 -> navigation / auto mode (accept /cmd_vel)
  * 0x21010202 -> stand up

Runs after `delay` seconds (to let `transfer` connect) and repeats each
command a few times for reliability.
"""

import time

import rclpy
from rclpy.node import Node

from transfer_interfaces.msg import MotionSimpleCMD

NAV_MODE_CODE = 0x21010C03
GET_UP_CODE = 0x21010202


class NavModeNode(Node):
    def __init__(self):
        super().__init__('nav_mode')

        self.declare_parameter('delay', 6.0)
        self.declare_parameter('repeat', 3)
        self.declare_parameter('retry_period', 0.1)

        self._delay = float(self.get_parameter('delay').value)
        self._repeat = max(1, int(self.get_parameter('repeat').value))
        period = float(self.get_parameter('retry_period').value)

        self._pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', 10)
        # Queue of messages to emit: repeat each code `repeat` times.
        self._queue = []
        for _ in range(self._repeat):
            for code in (NAV_MODE_CODE, GET_UP_CODE):
                self._queue.append(code)

        self._started = False
        self._deadline = time.monotonic() + self._delay
        self._timer = self.create_timer(period, self._tick)
        self.get_logger().info(
            f'Nav-mode bring-up scheduled in {self._delay:.1f}s')

    def _tick(self):
        if not self._started:
            if time.monotonic() < self._deadline:
                return
            self._started = True

        if not self._queue:
            self._timer.cancel()
            self.get_logger().info('Nav-mode bring-up commands sent')
            return

        code = self._queue.pop(0)
        msg = MotionSimpleCMD()
        msg.cmd_code = code
        msg.size = 0
        msg.type = 0
        self._pub.publish(msg)
        self.get_logger().debug(f'sent 0x{code:08X}')


def main(args=None):
    rclpy.init(args=args)
    node = NavModeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
