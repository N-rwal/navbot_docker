#!/usr/bin/env python3
"""Bridge a standard /goal_pose (PoseStamped) to nav2's NavigateToPose action.

Runs inside the Jazzy navigation container. A newer-distro PC (e.g. Lyrical)
can publish /goal_pose because geometry_msgs is wire-compatible, even though
its nav2_msgs action layout is not.
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


class GoalPoseBridge(Node):
    def __init__(self):
        super().__init__('goal_pose_bridge')

        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('action_name', '/navigate_to_pose')
        self.declare_parameter('default_frame', 'map')

        goal_topic = self.get_parameter('goal_topic').value
        action_name = self.get_parameter('action_name').value
        self.default_frame = self.get_parameter('default_frame').value

        self._client = ActionClient(self, NavigateToPose, action_name)
        self._goal_handle = None

        self.create_subscription(PoseStamped, goal_topic, self.on_goal, 10)
        self.get_logger().info(
            f'goal_pose bridge: {goal_topic} -> {action_name}')

    def on_goal(self, msg):
        goal = NavigateToPose.Goal()
        # Jazzy nav2_msgs names the goal field "pose" (not "goal").
        goal.pose = msg
        if not goal.pose.header.frame_id:
            goal.pose.header.frame_id = self.default_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        if not self._client.server_is_ready():
            self.get_logger().warning(
                'navigate_to_pose action server not ready; dropping goal')
            return

        self.get_logger().info(
            'nav goal: frame=%s x=%.2f y=%.2f' % (
                goal.pose.header.frame_id,
                goal.pose.pose.position.x,
                goal.pose.pose.position.y))
        self._client.send_goal_async(goal).add_done_callback(
            self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warning('nav goal rejected')
            return
        self._goal_handle = handle
        self.get_logger().info('nav goal accepted')
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        self.get_logger().info(f'nav goal finished, status={status}')
        self._goal_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = GoalPoseBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
