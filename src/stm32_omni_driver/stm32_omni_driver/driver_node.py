#!/usr/bin/env python3

import math

import serial
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import Twist


class STM32OmniDriver(Node):

    def __init__(self):
        super().__init__('stm32_omni_driver')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)

        self.declare_parameter('max_pwm', 255)

        self.declare_parameter('forward_gain', 1.0)
        self.declare_parameter('strafe_gain', 1.0)
        self.declare_parameter('rotation_gain', 1.0)

        self.declare_parameter('cmd_timeout', 0.5)

        # Minimum body command used for any non-zero request. The base needs a
        # fair amount of PWM to overcome stiction (keyboard 0.5 m/s works).
        self.declare_parameter('min_linear', 0.5)
        self.declare_parameter('min_angular', 0.5)
        # Per-wheel PWM floor for stiction (0 = off). Preferable to a body
        # velocity floor, which makes nav2 lurch/overshoot.
        self.declare_parameter('min_pwm', 0)
        # Commands below this are treated as zero (no idle buzz).
        self.declare_parameter('deadband', 0.02)
        # Per-wheel demand below this is not driven.
        self.declare_parameter('wheel_deadband', 0.01)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baudrate').value

        self.max_pwm = self.get_parameter('max_pwm').value

        self.forward_gain = self.get_parameter('forward_gain').value
        self.strafe_gain = self.get_parameter('strafe_gain').value
        self.rotation_gain = self.get_parameter('rotation_gain').value

        self.min_linear = self.get_parameter('min_linear').value
        self.min_angular = self.get_parameter('min_angular').value
        self.min_pwm = self.get_parameter('min_pwm').value
        self.deadband = self.get_parameter('deadband').value
        self.wheel_deadband = self.get_parameter('wheel_deadband').value

        self.timeout = self.get_parameter('cmd_timeout').value

        self.serial = serial.Serial(port, baud, timeout=1)

        self.last_cmd_time = self.get_clock().now()

        self.sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10)

        self.timer = self.create_timer(
            0.1,
            self.timeout_check)

        self.get_logger().info(
            f"Connected to STM32 on {port}; min_linear={self.min_linear} "
            f"min_angular={self.min_angular} min_pwm={self.min_pwm} "
            f"deadband={self.deadband}"
        )

    def _apply_min(self, value, minimum):
        if abs(value) < self.deadband:
            return 0.0
        if minimum > 0.0 and abs(value) < minimum:
            return math.copysign(minimum, value)
        return value

    def wheel_mix(self, forward, rotation, strafe):

        fl = forward - rotation + strafe
        fr = forward + rotation - strafe
        bl = forward - rotation - strafe
        br = forward + rotation + strafe

        wheels = [fl, fr, bl, br]

        max_mag = max(abs(w) for w in wheels)

        if max_mag > 1.0:
            wheels = [w / max_mag for w in wheels]

        duties = [0] * 8

        mapping = [
            (6, 7),  # FL
            (4, 5),  # FR
            (2, 3),  # BL
            (0, 1)   # BR
        ]

        for wheel, (fwd_ch, rev_ch) in zip(wheels, mapping):

            pwm = int(min(abs(wheel) * self.max_pwm,
                          self.max_pwm))

            if 0 < pwm < self.min_pwm:
                pwm = self.min_pwm

            if wheel > self.wheel_deadband:
                duties[fwd_ch] = pwm

            elif wheel < -self.wheel_deadband:
                duties[rev_ch] = pwm

        return duties

    def send(self, duties):
        try:
            self.serial.write(bytes(duties))
        except Exception as e:
            self.get_logger().error(str(e))

    def cmd_callback(self, msg):

        self.last_cmd_time = self.get_clock().now()

        vx = self._apply_min(msg.linear.x, self.min_linear)
        vy = self._apply_min(msg.linear.y, self.min_linear)
        wz = self._apply_min(msg.angular.z, self.min_angular)

        forward = vx * self.forward_gain
        strafe = -vy * self.strafe_gain
        rotation = wz * self.rotation_gain

        duties = self.wheel_mix(
            forward,
            rotation,
            strafe
        )

        self.send(duties)

    def timeout_check(self):

        elapsed = (
            self.get_clock().now()
            - self.last_cmd_time
        ).nanoseconds / 1e9

        if elapsed > self.timeout:
            self.send([0] * 8)


def main(args=None):

    rclpy.init(args=args)

    node = STM32OmniDriver()

    try:
        rclpy.spin(node)

    finally:
        node.send([0] * 8)
        node.serial.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
