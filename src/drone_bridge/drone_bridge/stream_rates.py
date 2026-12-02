import time

import rclpy
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandLong
from rclpy.node import Node

MAV_CMD_SET_MESSAGE_INTERVAL = 511


class StreamRates(Node):
    def __init__(self):
        super().__init__('stream_rates')

        self.declare_parameter('state_topic', '/mavros/state')
        self.declare_parameter('command_service', '/mavros/cmd/command')
        self.declare_parameter('attitude_hz', 20.0)
        self.declare_parameter('raw_imu_hz', 20.0)
        self.declare_parameter('position_hz', 10.0)
        self.declare_parameter('status_hz', 5.0)
        self.declare_parameter('battery_hz', 2.0)
        self.declare_parameter('startup_delay', 6.0)
        self.declare_parameter('repeat_period', 5.0)
        self.declare_parameter('repeat_count', 4)

        state_topic = self.get_parameter('state_topic').value
        service = self.get_parameter('command_service').value
        self.startup_delay = float(self.get_parameter('startup_delay').value)
        self.repeat_period = float(self.get_parameter('repeat_period').value)
        self.repeat_count = int(self.get_parameter('repeat_count').value)
        self.requests = [
            (30, float(self.get_parameter('attitude_hz').value)),
            (27, float(self.get_parameter('raw_imu_hz').value)),
            (32, float(self.get_parameter('position_hz').value)),
            (1, float(self.get_parameter('status_hz').value)),
            (147, float(self.get_parameter('battery_hz').value)),
        ]

        self.connected = False
        self.next_send = None
        self.sends = 0
        self.client = self.create_client(CommandLong, service)
        self.create_subscription(State, state_topic, self.state_cb, 10)
        self.timer = self.create_timer(1.0, self.timer_cb)

    def state_cb(self, msg):
        was_connected = self.connected
        self.connected = msg.connected
        if self.connected and not was_connected:
            self.next_send = time.monotonic() + self.startup_delay
            self.sends = 0
        elif not self.connected:
            self.next_send = None

    def timer_cb(self):
        if not self.connected or self.next_send is None:
            return
        now = time.monotonic()
        if now < self.next_send:
            return
        if not self.client.service_is_ready():
            self.next_send = now + 1.0
            return

        for message_id, hz in self.requests:
            req = CommandLong.Request()
            req.broadcast = False
            req.command = MAV_CMD_SET_MESSAGE_INTERVAL
            req.confirmation = 0
            req.param1 = float(message_id)
            req.param2 = float(1e6 / hz)
            req.param3 = 0.0
            req.param4 = 0.0
            req.param5 = 0.0
            req.param6 = 0.0
            req.param7 = 0.0
            self.client.call_async(req)

        self.sends += 1
        self.get_logger().info(
            'requested MAVLink stream intervals (%d/%d)'
            % (self.sends, self.repeat_count))
        if self.sends < self.repeat_count:
            self.next_send = now + self.repeat_period
        else:
            self.next_send = None


def main(args=None):
    rclpy.init(args=args)
    node = StreamRates()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
