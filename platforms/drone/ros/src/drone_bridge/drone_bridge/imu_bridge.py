import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class ImuBridge(Node):
    def __init__(self):
        super().__init__('imu_bridge')

        self.declare_parameter('imu_topic', '/ap/imu/experimental/data')
        self.declare_parameter('output_topic', '/imu/data')

        imu_topic = self.get_parameter('imu_topic').value
        output_topic = self.get_parameter('output_topic').value

        in_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.publisher = self.create_publisher(Imu, output_topic, 10)
        self.create_subscription(Imu, imu_topic, self.imu_cb, in_qos)

        self.get_logger().info('imu_bridge: %s -> %s' % (imu_topic, output_topic))

    def imu_cb(self, msg):
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'

        # AP_DDS publishes the IMU in the FRD body frame. ROS uses FLU:
        # forward stays, right -> -left, down -> -up.
        out.angular_velocity.x = msg.angular_velocity.x
        out.angular_velocity.y = -msg.angular_velocity.y
        out.angular_velocity.z = -msg.angular_velocity.z
        out.linear_acceleration.x = msg.linear_acceleration.x
        out.linear_acceleration.y = -msg.linear_acceleration.y
        out.linear_acceleration.z = -msg.linear_acceleration.z

        for i in range(9):
            out.angular_velocity_covariance[i] = msg.angular_velocity_covariance[i]
            out.linear_acceleration_covariance[i] = msg.linear_acceleration_covariance[i]

        # The AP_DDS IMU orientation is not usable (component order differs
        # from sensor_msgs/Imu); the EKF only consumes angular velocity here.
        out.orientation.x = 0.0
        out.orientation.y = 0.0
        out.orientation.z = 0.0
        out.orientation.w = 1.0
        out.orientation_covariance[0] = -1.0

        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
