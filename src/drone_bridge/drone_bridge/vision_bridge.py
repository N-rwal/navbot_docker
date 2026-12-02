import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class VisionBridge(Node):
    def __init__(self):
        super().__init__('vision_bridge')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/mavros/imu/data')
        self.declare_parameter('pose_topic', '/mavros/vision_pose/pose')
        self.declare_parameter('z_position', 0.0)

        odom_topic = self.get_parameter('odom_topic').value
        imu_topic = self.get_parameter('imu_topic').value
        pose_topic = self.get_parameter('pose_topic').value
        self.z_position = float(self.get_parameter('z_position').value)

        self.fc_yaw = None
        self.yaw_offset = None

        self.publisher = self.create_publisher(PoseStamped, pose_topic, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        self.create_subscription(Imu, imu_topic, self.imu_cb, qos_profile_sensor_data)

        self.get_logger().info(
            'vision_bridge: %s -> %s' % (odom_topic, pose_topic))

    def imu_cb(self, msg):
        if self.fc_yaw is None:
            self.fc_yaw = yaw_from_quaternion(msg.orientation)

    def odom_cb(self, msg):
        if self.fc_yaw is None:
            return

        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if self.yaw_offset is None:
            self.yaw_offset = self.fc_yaw - yaw
            self.get_logger().info(
                'vision yaw offset %.3f rad' % self.yaw_offset)

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x = msg.pose.pose.position.x
        pose.pose.position.y = msg.pose.pose.position.y
        pose.pose.position.z = self.z_position
        qx, qy, qz, qw = quaternion_from_yaw(yaw + self.yaw_offset)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.publisher.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = VisionBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
