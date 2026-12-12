import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class VisionBridge(Node):
    def __init__(self):
        super().__init__('vision_bridge')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('fc_pose_topic', '/ap/pose/filtered')
        self.declare_parameter('tf_topic', '/ap/tf')
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('z_position', 0.0)

        odom_topic = self.get_parameter('odom_topic').value
        fc_pose_topic = self.get_parameter('fc_pose_topic').value
        tf_topic = self.get_parameter('tf_topic').value
        self.parent_frame = self.get_parameter('parent_frame').value
        self.child_frame = self.get_parameter('child_frame').value
        self.z_position = float(self.get_parameter('z_position').value)

        self.fc_yaw = None
        self.yaw_offset = None

        qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.publisher = self.create_publisher(TFMessage, tf_topic, qos)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 10)
        self.create_subscription(PoseStamped, fc_pose_topic, self.fc_pose_cb, qos)

        self.get_logger().info(
            'vision_bridge: %s -> %s (frames %s -> %s), FC yaw from %s' % (
                odom_topic, tf_topic, self.parent_frame, self.child_frame,
                fc_pose_topic))

    def fc_pose_cb(self, msg):
        if self.fc_yaw is None:
            self.fc_yaw = yaw_from_quaternion(msg.pose.orientation)
            self.get_logger().info(
                'FC yaw reference %.3f rad' % self.fc_yaw)

    def odom_cb(self, msg):
        if self.fc_yaw is None:
            return

        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if self.yaw_offset is None:
            self.yaw_offset = wrap(self.fc_yaw - yaw)
            self.get_logger().info(
                'vision yaw offset %.3f rad' % self.yaw_offset)

        ts = TransformStamped()
        ts.header.stamp = msg.header.stamp
        ts.header.frame_id = self.parent_frame
        ts.child_frame_id = self.child_frame
        ts.transform.translation.x = msg.pose.pose.position.x
        ts.transform.translation.y = msg.pose.pose.position.y
        ts.transform.translation.z = self.z_position
        qx, qy, qz, qw = quaternion_from_yaw(wrap(yaw + self.yaw_offset))
        ts.transform.rotation.x = qx
        ts.transform.rotation.y = qy
        ts.transform.rotation.z = qz
        ts.transform.rotation.w = qw

        out = TFMessage()
        out.transforms = [ts]
        self.publisher.publish(out)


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
