"""ROS side of the agent: one node, cached state plus goal/cancel actions.

The node subscribes only to the few topics needed for status/pose, polls the
nav2 lifecycle manager's read-only is_active service, and owns the single
NavigateToPose action client used by the UI. FastAPI reads snapshots from
another thread; all shared state is guarded by a lock and commands are queued
for the ROS executor.
"""

from __future__ import annotations

import copy
import logging
import math
import os
import queue
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import JointState, LaserScan
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .controls import ARM_JOINT_NAMES, GRIPPER_JOINT

logger = logging.getLogger(__name__)

# navbot-moded writes this while a mapping session runs (nav2 keeps running now,
# so the lifecycle state alone can no longer distinguish mapping from nav).
_SESSION_FILE = os.environ.get(
    "NAVBOT_SESSION_FILE", "/data/.navbot-session.json")


def _stamp(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _yaw_to_quat(yaw: float):
    return 0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class _AgentNode(Node):
    def __init__(self, state: "RobotState", enable_tf: bool):
        super().__init__("navbot_agent")
        self._state = state
        self._active_pending = False
        self._active_since = 0.0
        self._active_handle = None
        self._sending = False
        self._cancel_pending = False
        self._zero_until = 0.0
        self._map_load_pending = False
        self._map_load_since = 0.0
        self._mission: dict | None = None
        self._mission_goal = False
        self._gripper_handle = None
        self._gripper_pending: dict | None = None

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        # AMCL latches /amcl_pose (RELIABLE + TRANSIENT_LOCAL); match it so the
        # last pose is available immediately and discovery is reliable.
        pose_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, "/map", state.on_map, map_qos)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", state.on_pose, pose_qos)
        # Best-effort is compatible with the reliable publishers too; these
        # callbacks only record receipt times for freshness.
        self.create_subscription(
            LaserScan, "/scan", state.on_scan,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(
            Odometry, "/odom", state.on_odom,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

        self._is_active_client = self.create_client(
            Trigger, "/lifecycle_manager_navigation/is_active")
        self.create_timer(2.0, self._poll_lifecycle)
        self.create_timer(2.0, self._poll_publishers)

        self._nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose")
        self._load_map_client = self.create_client(
            LoadMap, "/map_server/load_map")
        self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self._arm_traj_pub = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.create_subscription(
            JointState, "/joint_states", state.on_joint_state, 10)
        self._gripper_client = ActionClient(
            self, GripperCommand, "/gripper_controller/gripper_cmd")
        self._torque_client = self.create_client(
            SetBool, "/dynamixel_hardware_interface/set_dxl_torque")
        self.create_timer(0.05, self._process_commands)
        self.create_timer(0.05, self._teleop_tick)
        self.create_timer(0.1, self._watchdog)
        self.create_timer(1.0, self._poll_arm)

        if enable_tf:
            # Lightweight TF health: watch /tf and keep the stamps of the two
            # links that matter (AMCL/SLAM map->odom, odometry odom->base_link)
            # instead of running a full tf2 buffer on the Pi.
            try:
                self.create_subscription(
                    TFMessage, "/tf", state.on_tf,
                    QoSProfile(
                        depth=50,
                        reliability=ReliabilityPolicy.BEST_EFFORT))
            except Exception:
                logger.exception("TF subscription unavailable; continuing without it")

    def map_server_ready(self) -> bool:
        """True when the nav2 map_server load service is available (static)."""
        return self._load_map_client.service_is_ready()

    def _teleop_tick(self) -> None:
        try:
            publish, vx, vy, wz = self._state.teleop_command(time.monotonic())
            if not publish:
                return
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.linear.z = 0.0
            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = float(wz)
            self._cmd_vel_pub.publish(msg)
        except Exception:
            logger.debug("teleop tick failed", exc_info=True)

    def _poll_arm(self) -> None:
        try:
            controller_ready = self._arm_traj_pub.get_subscription_count() > 0
        except Exception:
            controller_ready = False
        try:
            gripper_ready = self._gripper_client.server_is_ready()
        except Exception:
            gripper_ready = False
        self._state.set_arm_ready(controller_ready, gripper_ready)

    def _poll_publishers(self) -> None:
        try:
            endpoints = self.get_publishers_info_by_topic("/map")
            names = sorted({
                ep.node_name
                if not ep.node_namespace or ep.node_namespace == "/"
                else f"{ep.node_namespace.rstrip('/')}/{ep.node_name}"
                for ep in endpoints
            })
            self._state.set_map_publishers(names)
        except Exception:
            logger.debug("could not query /map publishers", exc_info=True)

    def _poll_lifecycle(self) -> None:
        if self._active_pending:
            if time.monotonic() - self._active_since < 4.0:
                return
            # The nav container may have been stopped mid-call (mapping
            # transition); do not let one lost future block polling forever.
            self._active_pending = False
        try:
            if not self._is_active_client.service_is_ready():
                return
        except Exception:
            return
        self._active_pending = True
        self._active_since = time.monotonic()
        try:
            future = self._is_active_client.call_async(Trigger.Request())
            future.add_done_callback(self._on_active)
        except Exception:
            self._active_pending = False
            logger.debug("is_active call failed", exc_info=True)

    def _on_active(self, future) -> None:
        self._active_pending = False
        try:
            response = future.result()
            self._state.set_nav2_active(bool(response.success))
        except Exception:
            logger.debug("is_active response failed", exc_info=True)

    # -- NavigateToPose actions -------------------------------------------
    def _process_commands(self) -> None:
        while True:
            try:
                kind, payload = self._state.next_command()
            except queue.Empty:
                return
            if kind == "goal":
                self._send_goal(payload)
            elif kind == "cancel":
                self._cancel_goal()
            elif kind == "map_load":
                self._load_map(payload)
            elif kind == "initialpose":
                self._publish_initialpose(payload)
            elif kind == "mission_start":
                self._start_mission(payload)
            elif kind == "mission_pause":
                self._pause_mission()
            elif kind == "mission_resume":
                self._resume_mission()
            elif kind == "mission_cancel":
                self._cancel_mission()
            elif kind == "mission_loop":
                self._set_mission_loop(payload)
            elif kind == "arm_joints":
                self._publish_arm_joints(payload)
            elif kind == "arm_gripper":
                self._send_arm_gripper(payload)
            elif kind == "arm_torque":
                self._send_arm_torque(payload)

    def _send_goal(self, payload: dict) -> None:
        if self._sending or self._active_handle is not None:
            self._state.set_goal(
                state="rejected", error="another goal is active")
            if self._mission_goal:
                self._fail_mission("another goal is active")
            return
        try:
            if not self._nav_client.server_is_ready():
                self._state.set_goal(
                    state="rejected",
                    error="navigate_to_pose action server not ready")
                if self._mission_goal:
                    self._fail_mission(
                        "navigate_to_pose action server not ready")
                return
        except Exception:
            self._state.set_goal(
                state="rejected", error="action client unavailable")
            if self._mission_goal:
                self._fail_mission("action client unavailable")
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = payload.get("frame") or "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(payload["x"])
        goal.pose.pose.position.y = float(payload["y"])
        goal.pose.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quat(float(payload.get("yaw") or 0.0))
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._sending = True
        self._state.set_goal(state="sending", updated_at=time.monotonic())
        try:
            future = self._nav_client.send_goal_async(
                goal, feedback_callback=self._on_feedback)
            future.add_done_callback(self._on_goal_response)
        except Exception as exc:
            self._sending = False
            self._state.set_goal(
                state="rejected", error=f"send failed: {exc}")
            if self._mission_goal:
                self._fail_mission(f"send failed: {exc}")
            logger.exception("failed to send NavigateToPose goal")

    def _on_goal_response(self, future) -> None:
        self._sending = False
        try:
            handle = future.result()
        except Exception as exc:
            self._state.set_goal(
                state="rejected", error=f"goal response failed: {exc}")
            if self._mission_goal:
                self._fail_mission(f"goal response failed: {exc}")
            return
        if not handle.accepted:
            self._cancel_pending = False
            self._state.set_goal(
                state="rejected", error="nav2 rejected the goal")
            if self._mission_goal:
                self._fail_mission("nav2 rejected the goal")
            return

        self._active_handle = handle
        self._state.set_goal(state="active", updated_at=time.monotonic())
        handle.get_result_async().add_done_callback(self._on_goal_result)
        if self._cancel_pending:
            self._cancel_goal()

    def _on_feedback(self, message) -> None:
        try:
            distance = float(message.feedback.distance_remaining)
        except Exception:
            return
        self._state.set_goal(
            distance_remaining=distance, updated_at=time.monotonic())
        if self._mission is not None and self._mission_goal:
            self._state.set_mission(distance_remaining=distance)

    def _on_goal_result(self, future) -> None:
        self._active_handle = None
        self._cancel_pending = False
        try:
            status = int(future.result().status)
        except Exception as exc:
            self._state.set_goal(
                state="failed", error=f"result failed: {exc}")
            if self._mission_goal:
                self._fail_mission(f"result failed: {exc}")
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._state.set_goal(
                state="succeeded", result_status=status,
                distance_remaining=0.0, error=None)
        elif status == GoalStatus.STATUS_CANCELED:
            self._state.set_goal(
                state="canceled", result_status=status, error=None)
        elif status == GoalStatus.STATUS_ABORTED:
            self._state.set_goal(
                state="aborted", result_status=status,
                error="nav2 aborted the goal")
        else:
            self._state.set_goal(state="finished", result_status=status)
        if self._mission is not None and self._mission_goal:
            self._on_mission_goal_result(status)

    # -- missions ----------------------------------------------------------
    def _start_mission(self, payload: dict) -> None:
        if self._mission is not None or self._sending or \
                self._active_handle is not None:
            self._state.set_mission(
                state="rejected", error="another goal or mission is active")
            return
        waypoints = payload.get("waypoints") or []
        if not waypoints:
            self._state.set_mission(
                state="rejected", error="mission has no waypoints")
            return
        loop = bool(payload.get("loop", False))
        self._mission = {
            "name": payload.get("name"),
            "map": payload.get("map"),
            "waypoints": waypoints,
            "index": 0,
            "loop": loop,
            "paused": False,
            "canceling": False,
        }
        self._state.set_mission(
            state="running",
            name=payload.get("name"),
            map=payload.get("map"),
            index=0,
            total=len(waypoints),
            loop=loop,
            distance_remaining=None,
            error=None)
        self._send_mission_current()

    def _send_mission_current(self) -> None:
        if self._mission is None:
            return
        index = int(self._mission["index"])
        waypoints = self._mission["waypoints"]
        if index < 0 or index >= len(waypoints):
            self._finish_mission("succeeded")
            return
        waypoint = waypoints[index]
        now = time.monotonic()
        self._state.set_goal(
            state="sending",
            goal_id=f"{self._mission.get('name')}#{index + 1}",
            x=float(waypoint["x"]),
            y=float(waypoint["y"]),
            yaw=float(waypoint.get("yaw", 0.0)),
            frame="map",
            distance_remaining=None,
            result_status=None,
            error=None,
            sent_at=now,
            updated_at=now)
        self._mission_goal = True
        self._send_goal({
            "x": waypoint["x"],
            "y": waypoint["y"],
            "yaw": waypoint.get("yaw", 0.0),
            "frame": "map",
        })

    def _on_mission_goal_result(self, status: int) -> None:
        self._mission_goal = False
        mission = self._mission
        if mission is None:
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            next_index = mission["index"] + 1
            if next_index >= len(mission["waypoints"]):
                if mission.get("loop"):
                    next_index = 0
                else:
                    self._finish_mission("succeeded")
                    return
            if mission.get("paused"):
                mission["index"] = next_index
                self._state.set_mission(
                    state="paused", index=next_index,
                    distance_remaining=None, error=None)
                return
            mission["index"] = next_index
            self._state.set_mission(
                index=next_index, distance_remaining=None)
            self._send_mission_current()
        elif status == GoalStatus.STATUS_CANCELED:
            if mission.get("canceling"):
                self._finish_mission("canceled")
            elif mission.get("paused"):
                self._state.set_mission(
                    state="paused", distance_remaining=None, error=None)
            else:
                self._finish_mission("canceled")
        elif status == GoalStatus.STATUS_ABORTED:
            self._finish_mission("failed", "nav2 aborted the goal")
        else:
            self._finish_mission(
                "failed", f"goal finished with status {status}")

    def _finish_mission(self, state: str, error: str | None = None) -> None:
        mission = self._mission
        if mission is not None:
            self._state.set_mission(
                state=state,
                name=mission.get("name"),
                map=mission.get("map"),
                index=mission.get("index", 0),
                total=len(mission.get("waypoints") or []),
                distance_remaining=None,
                error=error)
        self._mission = None
        self._mission_goal = False

    def _fail_mission(self, error: str) -> None:
        self._finish_mission("failed", error)

    def _pause_mission(self) -> None:
        mission = self._mission
        if mission is None or mission.get("paused"):
            return
        mission["paused"] = True
        self._state.set_mission(state="paused", error=None)
        if self._sending or self._active_handle is not None:
            self._cancel_goal()

    def _resume_mission(self) -> None:
        mission = self._mission
        if mission is None or not mission.get("paused"):
            return
        if self._sending or self._active_handle is not None:
            return
        mission["paused"] = False
        self._state.set_mission(state="running", error=None)
        self._send_mission_current()

    def _cancel_mission(self) -> None:
        mission = self._mission
        if mission is None:
            return
        mission["canceling"] = True
        mission["paused"] = False
        self._state.set_mission(state="canceling", error=None)
        if self._sending or self._active_handle is not None:
            self._cancel_goal()
        else:
            self._finish_mission("canceled")

    def _set_mission_loop(self, payload: dict) -> None:
        if self._mission is None:
            return
        loop = bool(payload.get("loop", False))
        self._mission["loop"] = loop
        self._state.set_mission(loop=loop)

    def _cancel_goal(self) -> None:
        self._zero_until = time.monotonic() + 1.0
        if self._sending:
            self._cancel_pending = True
            self._state.set_goal(state="canceling")
            return
        if self._active_handle is None:
            self._cancel_pending = False
            self._state.set_goal(state="canceled", error="no active goal")
            return
        self._state.set_goal(state="canceling")
        try:
            future = self._active_handle.cancel_goal_async()
            future.add_done_callback(self._on_cancel_response)
        except Exception as exc:
            self._state.set_goal(
                state="active", error=f"cancel failed: {exc}")

    def _on_cancel_response(self, future) -> None:
        try:
            response = future.result()
            if not response.goals_canceling:
                logger.warning("cancel request matched no active goals")
        except Exception:
            logger.debug("cancel response failed", exc_info=True)

    def _watchdog(self) -> None:
        # Brief zero-velocity burst after cancel: nav2 stops on its own, this
        # gives the STM32 driver a hard stop if a smoothed command is in flight.
        if time.monotonic() < self._zero_until:
            self._cmd_vel_pub.publish(Twist())

    # -- map_server load ---------------------------------------------------
    def _load_map(self, payload: dict) -> None:
        if self._map_load_pending:
            if time.monotonic() - self._map_load_since < 10.0:
                self._state.set_map_load(
                    state="rejected",
                    error="another map load is in progress")
                return
            self._map_load_pending = False
        name = payload.get("name")
        url = payload.get("url")
        try:
            if not self._load_map_client.service_is_ready():
                self._state.set_map_load(
                    state="rejected", name=name,
                    error="map_server load service is not ready")
                return
            request = LoadMap.Request()
            request.map_url = str(url)
            self._map_load_pending = True
            self._map_load_since = time.monotonic()
            self._state.set_map_load(state="loading", name=name, error=None)
            future = self._load_map_client.call_async(request)
            future.add_done_callback(self._on_map_load)
        except Exception as exc:
            self._map_load_pending = False
            self._state.set_map_load(
                state="failed", name=name, error=str(exc))

    def _on_map_load(self, future) -> None:
        self._map_load_pending = False
        try:
            response = future.result()
            result = int(getattr(response, "result", 0))
        except Exception as exc:
            self._state.set_map_load(state="failed", error=str(exc))
            return
        if result == 0:
            self._state.set_map_load(state="succeeded", error=None)
        else:
            self._state.set_map_load(
                state="failed", error=f"map_server result {result}")


    # -- arm ---------------------------------------------------------------
    def _publish_arm_joints(self, payload: dict) -> None:
        positions = list(payload.get("positions") or [])
        try:
            if self._arm_traj_pub.get_subscription_count() <= 0:
                self._state.set_arm_command(
                    error="arm controller is not listening")
                return
            msg = JointTrajectory()
            # Header stamp stays zero so the JTC treats time_from_start=0 as
            # "now" (a non-zero stamp makes a zero-duration point end in the
            # past and the controller rejects it).
            msg.joint_names = list(ARM_JOINT_NAMES)
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in positions]
            point.time_from_start.sec = 0
            point.time_from_start.nanosec = 0
            msg.points.append(point)
            self._arm_traj_pub.publish(msg)
            self._state.set_arm_command(error=None)
        except Exception as exc:
            logger.exception("failed to publish arm trajectory")
            self._state.set_arm_command(error=f"publish failed: {exc}")

    def _send_arm_gripper(self, payload: dict) -> None:
        if self._gripper_handle is not None:
            self._gripper_pending = payload
            try:
                self._gripper_handle.cancel_goal_async()
            except Exception:
                logger.debug("gripper cancel failed", exc_info=True)
            return
        self._send_arm_gripper_now(payload)

    def _send_arm_gripper_now(self, payload: dict) -> None:
        try:
            if not self._gripper_client.server_is_ready():
                self._state.set_gripper(
                    state="rejected", position=payload.get("position"),
                    error="gripper action server not ready")
                return
            goal = GripperCommand.Goal()
            goal.command.position = float(payload["position"])
            goal.command.max_effort = float(payload.get("max_effort", 10.0))
            self._state.set_gripper(
                state="sending", position=goal.command.position, error=None)
            future = self._gripper_client.send_goal_async(goal)
            future.add_done_callback(self._on_gripper_goal_response)
        except Exception as exc:
            logger.exception("failed to send gripper goal")
            self._state.set_gripper(
                state="rejected", position=payload.get("position"),
                error=f"send failed: {exc}")
            self._flush_gripper_pending()

    def _flush_gripper_pending(self) -> None:
        if self._gripper_pending is not None:
            payload = self._gripper_pending
            self._gripper_pending = None
            self._send_arm_gripper_now(payload)

    def _on_gripper_goal_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self._gripper_handle = None
            self._state.set_gripper(
                state="failed", error=f"goal response failed: {exc}")
            self._flush_gripper_pending()
            return
        if not handle.accepted:
            self._gripper_handle = None
            self._state.set_gripper(
                state="rejected", error="gripper controller rejected the goal")
            self._flush_gripper_pending()
            return
        self._gripper_handle = handle
        self._state.set_gripper(state="active", error=None)
        handle.get_result_async().add_done_callback(self._on_gripper_result)

    def _on_gripper_result(self, future) -> None:
        self._gripper_handle = None
        try:
            wrapped = future.result()
            status = int(wrapped.status)
        except Exception as exc:
            self._state.set_gripper(
                state="failed", error=f"result failed: {exc}")
            self._flush_gripper_pending()
            return
        result = getattr(wrapped, "result", None)
        if result is not None:
            self._state.set_gripper_result(
                position=getattr(result, "position", None),
                effort=getattr(result, "effort", None),
                stalled=getattr(result, "stalled", None),
                reached_goal=getattr(result, "reached_goal", None))
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._state.set_gripper(state="succeeded", error=None)
        elif status == GoalStatus.STATUS_CANCELED:
            self._state.set_gripper(state="canceled", error=None)
        elif status == GoalStatus.STATUS_ABORTED:
            self._state.set_gripper(
                state="failed", error="gripper controller aborted the goal")
        else:
            self._state.set_gripper(
                state="finished", error=f"goal finished with status {status}")
        self._flush_gripper_pending()

    def _send_arm_torque(self, payload: dict) -> None:
        enabled = bool(payload.get("enabled"))
        try:
            if not self._torque_client.service_is_ready():
                self._state.finish_arm_torque(
                    enabled, False, "torque service not available")
                return
            request = SetBool.Request()
            request.data = enabled
            future = self._torque_client.call_async(request)
            future.add_done_callback(
                lambda fut: self._on_arm_torque_result(enabled, fut))
        except Exception as exc:
            logger.exception("failed to call torque service")
            self._state.finish_arm_torque(
                enabled, False, f"torque service call failed: {exc}")

    def _on_arm_torque_result(self, enabled: bool, future) -> None:
        try:
            response = future.result()
            self._state.finish_arm_torque(
                enabled, bool(response.success), str(response.message))
        except Exception as exc:
            self._state.finish_arm_torque(
                enabled, False, f"torque service failed: {exc}")

    # -- initial pose ------------------------------------------------------
    def _publish_initialpose(self, payload: dict) -> None:
        try:
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(payload["x"])
            msg.pose.pose.position.y = float(payload["y"])
            msg.pose.pose.position.z = 0.0
            qx, qy, qz, qw = _yaw_to_quat(float(payload.get("yaw") or 0.0))
            msg.pose.pose.orientation.x = qx
            msg.pose.pose.orientation.y = qy
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            covariance = [0.0] * 36
            covariance[0] = covariance[7] = 0.25
            covariance[35] = 0.07
            msg.pose.covariance = covariance
            # Publish a few times so discovery races do not drop the re-seed.
            for _ in range(3):
                self._initialpose_pub.publish(msg)
                time.sleep(0.05)
                msg.header.stamp = self.get_clock().now().to_msg()
        except Exception:
            logger.exception("failed to publish initial pose")


class RobotState:
    def __init__(self, enable_tf: bool = True):
        self._lock = threading.RLock()
        self.enable_tf = enable_tf

        self._pose: dict | None = None
        self._pose_rx: float | None = None
        self._map: dict | None = None
        self._map_data: bytes | None = None
        self._map_rx: float | None = None
        self._scan_rx: float | None = None
        self._odom_rx: float | None = None

        self._nav2_active: bool | None = None
        self._nav2_rx: float | None = None
        self._map_publishers: list[str] = []
        self._map_odom: dict | None = None
        self._odom_base: dict | None = None
        self._commands: queue.Queue = queue.Queue()
        self._map_load: dict = {
            "state": "idle",
            "name": None,
            "error": None,
            "updated_at": None,
        }
        self._goal: dict = {
            "state": "idle",
            "goal_id": None,
            "x": None,
            "y": None,
            "yaw": None,
            "frame": "map",
            "distance_remaining": None,
            "result_status": None,
            "error": None,
            "sent_at": None,
            "updated_at": None,
        }
        self._mission: dict = {
            "state": "idle",
            "name": None,
            "map": None,
            "index": 0,
            "total": 0,
            "loop": False,
            "distance_remaining": None,
            "error": None,
            "updated_at": None,
        }
        self._odom_twist: dict = {
            "vx": 0.0,
            "vy": 0.0,
            "wz": 0.0,
            "updated_at": None,
        }
        self._teleop: dict = {
            "vx": 0.0,
            "vy": 0.0,
            "wz": 0.0,
            "active": False,
            "expires_at": None,
            "updated_at": None,
            "zero_until": 0.0,
        }
        self._arm: dict = {
            "joints": {},
            "efforts": {},
            "stamp": None,
            "rx": None,
            "controller_ready": False,
            "gripper_ready": False,
            "command_error": None,
            "command_updated_at": None,
            "gripper": {
                "state": "idle",
                "position": None,
                "target": None,
                "error": None,
                "stalled": None,
                "reached_goal": None,
                "result_position": None,
                "result_effort": None,
                "updated_at": None,
            },
            "torque": {
                "enabled": True,
                "pending": None,
                "error": None,
                "updated_at": None,
            },
        }

        self._node: _AgentNode | None = None
        self._executor = None
        self._thread: threading.Thread | None = None
        self.ros_ok = False

    # -- lifecycle ---------------------------------------------------------
    def start(self) -> None:
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor

            if not rclpy.ok():
                try:
                    from rclpy.signals import SignalHandlerOptions
                    rclpy.init(
                        args=None,
                        signal_handler_options=SignalHandlerOptions.NO,
                    )
                except (ImportError, TypeError):
                    rclpy.init(args=None)

            self._node = _AgentNode(self, self.enable_tf)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._thread = threading.Thread(
                target=self._spin, name="navbot-agent-rclpy", daemon=True)
            self._thread.start()
            self.ros_ok = True
            logger.info("ROS node /navbot_agent started (tf=%s)", self.enable_tf)
        except Exception:
            self.ros_ok = False
            logger.exception("failed to start ROS node; serving HTTP without ROS")

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception:
            logger.exception("ROS executor stopped unexpectedly")

    def stop(self) -> None:
        try:
            if self._executor is not None:
                self._executor.shutdown(timeout_sec=1.0)
        except Exception:
            logger.debug("executor shutdown failed", exc_info=True)
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        try:
            if self._node is not None:
                self._node.destroy_node()
        except Exception:
            logger.debug("node destroy failed", exc_info=True)
        try:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            logger.debug("rclpy shutdown failed", exc_info=True)

    # -- ROS callbacks -----------------------------------------------------
    def on_pose(self, msg: PoseWithCovarianceStamped) -> None:
        pose = msg.pose.pose
        with self._lock:
            self._pose = {
                "frame_id": msg.header.frame_id or "map",
                "stamp": _stamp(msg.header.stamp),
                "position": {
                    "x": pose.position.x,
                    "y": pose.position.y,
                    "z": pose.position.z,
                },
                "orientation": {
                    "x": pose.orientation.x,
                    "y": pose.orientation.y,
                    "z": pose.orientation.z,
                    "w": pose.orientation.w,
                },
                "yaw": _quat_to_yaw(pose.orientation),
                "covariance": list(msg.pose.covariance),
                "source": "amcl",
            }
            self._pose_rx = time.monotonic()

    def on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        with self._lock:
            self._map = {
                "frame_id": msg.header.frame_id or "map",
                "width": int(info.width),
                "height": int(info.height),
                "resolution": float(info.resolution),
                "origin": [
                    info.origin.position.x,
                    info.origin.position.y,
                    _quat_to_yaw(info.origin.orientation),
                ],
                "load_time": _stamp(info.map_load_time),
                "stamp": _stamp(msg.header.stamp),
            }
            self._map_data = bytes(value & 0xFF for value in msg.data)
            self._map_rx = time.monotonic()

    def on_scan(self, _msg: LaserScan) -> None:
        with self._lock:
            self._scan_rx = time.monotonic()

    def on_odom(self, msg: Odometry) -> None:
        with self._lock:
            self._odom_rx = time.monotonic()
            twist = msg.twist.twist
            self._odom_twist = {
                "vx": float(twist.linear.x),
                "vy": float(twist.linear.y),
                "wz": float(twist.angular.z),
                "updated_at": time.monotonic(),
            }

    def on_joint_state(self, msg: JointState) -> None:
        joints = {}
        for name, position in zip(msg.name, msg.position):
            try:
                joints[str(name)] = float(position)
            except (TypeError, ValueError):
                continue
        efforts = {}
        for name, effort in zip(msg.name, msg.effort):
            try:
                efforts[str(name)] = float(effort)
            except (TypeError, ValueError):
                continue
        now = time.monotonic()
        with self._lock:
            prev_rx = self._arm.get("rx")
            if prev_rx is not None and (now - prev_rx) > 2.0:
                # Arm container restarted: active xacro boots with torque on.
                self._arm["torque"] = {
                    "enabled": True,
                    "pending": None,
                    "error": None,
                    "updated_at": now,
                }
            self._arm["joints"] = joints
            self._arm["efforts"] = efforts
            self._arm["stamp"] = _stamp(msg.header.stamp)
            self._arm["rx"] = now

    def on_tf(self, msg: TFMessage) -> None:
        with self._lock:
            for transform in msg.transforms:
                child = transform.child_frame_id.lstrip("/")
                parent = transform.header.frame_id.lstrip("/")
                if child == "odom" and parent == "map":
                    self._map_odom = {
                        "x": transform.transform.translation.x,
                        "y": transform.transform.translation.y,
                        "yaw": _quat_to_yaw(transform.transform.rotation),
                        "stamp": _stamp(transform.header.stamp),
                    }
                elif child == "base_link" and parent == "odom":
                    self._odom_base = {
                        "x": transform.transform.translation.x,
                        "y": transform.transform.translation.y,
                        "yaw": _quat_to_yaw(transform.transform.rotation),
                        "stamp": _stamp(transform.header.stamp),
                    }

    # -- shared state setters ---------------------------------------------
    def set_map_publishers(self, names: list[str]) -> None:
        with self._lock:
            self._map_publishers = names

    def set_nav2_active(self, active: bool) -> None:
        with self._lock:
            self._nav2_active = active
            self._nav2_rx = time.monotonic()

    # -- teleop ------------------------------------------------------------
    def request_teleop(self, vx: float, vy: float, wz: float,
                       ttl_s: float) -> None:
        now = time.monotonic()
        with self._lock:
            self._teleop.update({
                "vx": float(vx),
                "vy": float(vy),
                "wz": float(wz),
                "active": True,
                "expires_at": now + max(0.05, float(ttl_s)),
                "updated_at": now,
                "zero_until": 0.0,
            })

    def request_teleop_stop(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._clear_teleop_locked(now)

    def _clear_teleop_locked(self, now: float) -> None:
        was_active = bool(self._teleop.get("active"))
        self._teleop.update({
            "vx": 0.0,
            "vy": 0.0,
            "wz": 0.0,
            "active": False,
            "expires_at": None,
        })
        if was_active:
            self._teleop["updated_at"] = now
            self._teleop["zero_until"] = max(
                float(self._teleop.get("zero_until") or 0.0), now + 1.0)

    def teleop_command(self, now: float) -> tuple[bool, float, float, float]:
        with self._lock:
            teleop = self._teleop
            expires_at = teleop.get("expires_at")
            if teleop.get("active") and expires_at is not None \
                    and now < float(expires_at):
                return True, float(teleop["vx"]), float(teleop["vy"]), \
                    float(teleop["wz"])
            if teleop.get("active"):
                self._clear_teleop_locked(now)
            if now < float(teleop.get("zero_until") or 0.0):
                return True, 0.0, 0.0, 0.0
            return False, 0.0, 0.0, 0.0

    def teleop_snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            teleop = copy.deepcopy(self._teleop)
        expires_at = teleop.get("expires_at")
        active = bool(
            teleop.get("active") and expires_at is not None
            and now < float(expires_at))
        data = {
            "active": active,
            "vx": teleop["vx"] if active else 0.0,
            "vy": teleop["vy"] if active else 0.0,
            "wz": teleop["wz"] if active else 0.0,
            "age_s": _age(now, teleop.get("updated_at")),
            "expires_in_s": (
                round(max(0.0, float(expires_at) - now), 3)
                if active else None),
        }
        return data

    # -- arm ---------------------------------------------------------------
    def set_arm_ready(self, controller_ready: bool,
                      gripper_ready: bool) -> None:
        with self._lock:
            self._arm["controller_ready"] = bool(controller_ready)
            self._arm["gripper_ready"] = bool(gripper_ready)

    def set_arm_command(self, error: str | None = None) -> None:
        with self._lock:
            self._arm["command_error"] = error
            self._arm["command_updated_at"] = time.monotonic()

    def set_gripper(self, state: str, position: float | None = None,
                    error: str | None = None) -> None:
        with self._lock:
            gripper = self._arm["gripper"]
            gripper["state"] = state
            if position is not None:
                gripper["target"] = float(position)
            gripper["error"] = error
            gripper["updated_at"] = time.monotonic()

    def set_gripper_result(self, position: float | None = None,
                           effort: float | None = None,
                           stalled: bool | None = None,
                           reached_goal: bool | None = None) -> None:
        with self._lock:
            gripper = self._arm["gripper"]
            gripper["result_position"] = (
                None if position is None else float(position))
            gripper["result_effort"] = (
                None if effort is None else float(effort))
            gripper["stalled"] = (
                None if stalled is None else bool(stalled))
            gripper["reached_goal"] = (
                None if reached_goal is None else bool(reached_goal))
            gripper["updated_at"] = time.monotonic()

    def request_arm_torque(self, enabled: bool) -> None:
        now = time.monotonic()
        with self._lock:
            torque = self._arm["torque"]
            torque.update({
                "pending": bool(enabled),
                "error": None,
                "updated_at": now,
            })
        self._commands.put(("arm_torque", {"enabled": bool(enabled)}))

    def finish_arm_torque(self, enabled: bool, success: bool,
                          message: str = "") -> None:
        now = time.monotonic()
        with self._lock:
            torque = self._arm["torque"]
            torque["pending"] = None
            torque["updated_at"] = now
            if success:
                torque["enabled"] = bool(enabled)
                torque["error"] = None
            else:
                torque["error"] = message or "torque service failed"

    def request_arm_joints(self, positions: list[float]) -> None:
        self._commands.put(("arm_joints", {"positions": list(positions)}))

    def request_arm_gripper(self, position: float,
                            max_effort: float) -> None:
        now = time.monotonic()
        with self._lock:
            gripper = self._arm["gripper"]
            gripper.update({
                "state": "queued",
                "target": float(position),
                "error": None,
                "stalled": None,
                "reached_goal": None,
                "result_position": None,
                "result_effort": None,
                "updated_at": now,
            })
        self._commands.put(("arm_gripper", {
            "position": float(position),
            "max_effort": float(max_effort),
        }))

    def arm_snapshot(self, limits: dict | None = None) -> dict:
        now = time.monotonic()
        with self._lock:
            arm = copy.deepcopy(self._arm)
            rx = arm.get("rx")
            joints = arm.get("joints") or {}
            efforts = arm.get("efforts") or {}
            gripper = arm.get("gripper") or {}
            torque = arm.get("torque") or {}
        age = _age(now, rx)
        fresh = rx is not None and (now - rx) < 2.0
        controller_ready = bool(arm.get("controller_ready"))
        gripper_ready = bool(arm.get("gripper_ready"))
        available = controller_ready and fresh
        positions = [joints.get(name) for name in ARM_JOINT_NAMES]
        gripper_position = joints.get(GRIPPER_JOINT, gripper.get("position"))
        return {
            "available": available,
            "controller_ready": controller_ready,
            "gripper_ready": gripper_ready,
            "joint_names": list(ARM_JOINT_NAMES),
            "positions": positions,
            "joints": {name: float(value) for name, value in joints.items()},
            "efforts": {
                name: float(value) for name, value in efforts.items()
            },
            "limits": limits,
            "gripper": {
                "position": gripper_position,
                "effort": efforts.get(GRIPPER_JOINT),
                "state": gripper.get("state", "idle"),
                "target": gripper.get("target"),
                "error": gripper.get("error"),
                "stalled": gripper.get("stalled"),
                "reached_goal": gripper.get("reached_goal"),
                "result_position": gripper.get("result_position"),
                "result_effort": gripper.get("result_effort"),
                "age_s": _age(now, gripper.get("updated_at")),
            },
            "torque": {
                "enabled": bool(torque.get("enabled", True)),
                "pending": torque.get("pending"),
                "error": torque.get("error"),
                "age_s": _age(now, torque.get("updated_at")),
            },
            "command_error": arm.get("command_error"),
            "command_age_s": _age(now, arm.get("command_updated_at")),
            "age_s": age,
        }

    # -- goal commands -----------------------------------------------------
    def request_goal(self, x: float, y: float, yaw: float,
                     frame: str, goal_id: str) -> None:
        now = time.monotonic()
        with self._lock:
            self._clear_teleop_locked(now)
            self._goal.update({
                "state": "queued",
                "goal_id": goal_id,
                "x": float(x),
                "y": float(y),
                "yaw": float(yaw),
                "frame": frame or "map",
                "distance_remaining": None,
                "result_status": None,
                "error": None,
                "sent_at": now,
                "updated_at": now,
            })
        self._commands.put(("goal", {
            "x": float(x), "y": float(y), "yaw": float(yaw),
            "frame": frame or "map", "goal_id": goal_id,
        }))

    def request_cancel(self) -> None:
        self._commands.put(("cancel", None))

    # -- mission commands --------------------------------------------------
    def request_mission_start(self, name: str, map_name: str,
                              waypoints: list[dict],
                              loop: bool = False) -> None:
        now = time.monotonic()
        with self._lock:
            self._clear_teleop_locked(now)
            self._mission.update({
                "state": "queued",
                "name": name,
                "map": map_name,
                "index": 0,
                "total": len(waypoints),
                "loop": bool(loop),
                "distance_remaining": None,
                "error": None,
                "updated_at": now,
            })
        self._commands.put(("mission_start", {
            "name": name,
            "map": map_name,
            "waypoints": waypoints,
            "loop": bool(loop),
        }))

    def request_mission_pause(self, name: str | None = None) -> None:
        payload = {"name": name} if name else {}
        self._commands.put(("mission_pause", payload))

    def request_mission_resume(self, name: str | None = None) -> None:
        payload = {"name": name} if name else {}
        self._commands.put(("mission_resume", payload))

    def request_mission_cancel(self, name: str | None = None) -> None:
        with self._lock:
            if self._mission.get("state") in (
                    "queued", "running", "paused", "canceling"):
                self._mission["state"] = "canceling"
                self._mission["updated_at"] = time.monotonic()
        payload = {"name": name} if name else {}
        self._commands.put(("mission_cancel", payload))

    def request_mission_loop(self, loop: bool,
                             name: str | None = None) -> None:
        with self._lock:
            self._mission["loop"] = bool(loop)
            self._mission["updated_at"] = time.monotonic()
        self._commands.put(("mission_loop", {
            "name": name, "loop": bool(loop)}))

    def set_mission(self, **changes) -> None:
        with self._lock:
            self._mission.update(changes)
            self._mission["updated_at"] = time.monotonic()

    def mission_snapshot(self) -> dict:
        with self._lock:
            mission = copy.deepcopy(self._mission)
        mission["age_s"] = _age(time.monotonic(), mission.get("updated_at"))
        mission["active"] = mission.get("state") in (
            "queued", "running", "paused", "canceling")
        return mission

    def next_command(self) -> tuple[str, dict | None]:
        return self._commands.get_nowait()

    def set_goal(self, **changes) -> None:
        with self._lock:
            self._goal.update(changes)
            if "updated_at" not in changes:
                self._goal["updated_at"] = time.monotonic()

    def map_server_ready(self) -> bool:
        """True when the nav2 map_server load service is available (static)."""
        node = self._node
        return bool(node is not None and node.map_server_ready())

    def request_map_load(self, name: str, url: str) -> None:
        with self._lock:
            self._map_load.update({
                "state": "queued",
                "name": name,
                "error": None,
                "updated_at": time.monotonic(),
            })
        self._commands.put(("map_load", {"name": name, "url": url}))

    def set_map_load(self, **changes) -> None:
        with self._lock:
            self._map_load.update(changes)
            self._map_load["updated_at"] = time.monotonic()

    def map_load_snapshot(self) -> dict:
        with self._lock:
            data = copy.deepcopy(self._map_load)
        data["age_s"] = _age(time.monotonic(), data.get("updated_at"))
        data["active"] = data["state"] in ("queued", "loading")
        return data

    def goal_snapshot(self) -> dict:
        with self._lock:
            goal = copy.deepcopy(self._goal)
        goal["age_s"] = _age(time.monotonic(), goal.get("updated_at"))
        goal["active"] = goal["state"] in (
            "queued", "sending", "active", "canceling")
        return goal

    def request_initialpose(self, x: float, y: float, yaw: float) -> None:
        self._commands.put((
            "initialpose", {"x": float(x), "y": float(y),
                            "yaw": float(yaw)}))

    def live_map_snapshot(self) -> tuple[dict | None, bytes | None]:
        with self._lock:
            return copy.deepcopy(self._map), self._map_data

    # -- snapshot ----------------------------------------------------------
    def snapshot(self) -> dict:
        now = time.monotonic()
        with self._lock:
            pose = copy.deepcopy(self._pose)
            active_map = copy.deepcopy(self._map)
            map_odom = copy.deepcopy(self._map_odom)
            odom_base = copy.deepcopy(self._odom_base)
            amcl_age = _stamp_age(pose["stamp"]) if pose else None
            if amcl_age is None:
                amcl_age = _age(now, self._pose_rx)
            pose_age = amcl_age
            map_age = _age(now, self._map_rx)
            scan_age = _age(now, self._scan_rx)
            odom_age = _age(now, self._odom_rx)
            nav2_active = self._nav2_active
            if self._nav2_rx is None or now - self._nav2_rx > 3.0:
                nav2_active = None
            publishers = list(self._map_publishers)
            odom_twist = copy.deepcopy(self._odom_twist)

        # Compose map -> odom and odom -> base_link into a live map pose. This
        # keeps the marker moving smoothly even when AMCL is not republishing
        # /amcl_pose (it only updates after update_min_d / update_min_a).
        map_odom_age = (
            _stamp_age(map_odom["stamp"]) if map_odom else None)
        odom_base_age = (
            _stamp_age(odom_base["stamp"]) if odom_base else None)
        if map_odom and odom_base:
            cos_y = math.cos(map_odom["yaw"])
            sin_y = math.sin(map_odom["yaw"])
            bx = odom_base["x"]
            by = odom_base["y"]
            yaw = map_odom["yaw"] + odom_base["yaw"]
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            qx, qy, qz, qw = _yaw_to_quat(yaw)
            ages = [a for a in (map_odom_age, odom_base_age)
                    if a is not None]
            pose = {
                "frame_id": "map",
                "stamp": max(map_odom["stamp"], odom_base["stamp"]),
                "position": {
                    "x": map_odom["x"] + cos_y * bx - sin_y * by,
                    "y": map_odom["y"] + sin_y * bx + cos_y * by,
                    "z": 0.0,
                },
                "orientation": {"x": qx, "y": qy, "z": qz, "w": qw},
                "yaw": yaw,
                "covariance": None,
                "source": "tf",
            }
            pose_age = max(ages) if ages else None

        tf = None
        if self.enable_tf:
            tf = {
                "ok": (
                    map_odom_age is not None and map_odom_age < 2.0
                    and odom_base_age is not None and odom_base_age < 2.0
                ),
                "map_odom_age_s": map_odom_age,
                "odom_base_link_age_s": odom_base_age,
            }

        pose_fresh = pose_age is not None and pose_age < 5.0
        map_fresh = map_age is not None and map_age < 10.0
        joined = " ".join(publishers)

        # DDS publisher info can linger after a container stops, so let the
        # nav2 lifecycle state win: active nav2 => navigation; otherwise a
        # rtabmap publisher means SLAM/mapping.
        if nav2_active is True:
            mode = "navigation"
        elif "rtabmap" in joined:
            mode = "mapping"
        elif not publishers and not pose_fresh and not map_fresh:
            mode = "idle"
        else:
            mode = "unknown"
        # nav2 now runs during mapping too, so use the helper's session marker
        # to report mode=mapping (and gate goals) while a map is being built.
        try:
            mapping_session = os.path.exists(_SESSION_FILE)
        except OSError:
            mapping_session = False
        if mapping_session:
            mode = "mapping"

        localized = (
            mode in ("navigation", "mapping")
            and map_odom_age is not None
            and map_odom_age < 2.0
        )
        if not self.enable_tf:
            # Without TF health, fall back to the latched AMCL pose age. Note
            # this can look stale on a stationary robot because AMCL only
            # updates (and republishes) after update_min_d / update_min_a.
            localized = (
                mode == "navigation"
                and pose_age is not None
                and pose_age < 5.0
            )
        if pose is not None:
            pose["age_s"] = pose_age
            pose["localized"] = localized
        # In static navigation /map is latched and only published once, so the
        # time since receipt would grow forever. Only report an age for live
        # (SLAM/mapping) maps, where /map is republished as it changes.
        live_map_age = map_age if mode == "mapping" else None
        if active_map is not None:
            active_map["age_s"] = live_map_age

        return {
            "mode": mode,
            "ros_ok": self.ros_ok,
            "nav2_active": nav2_active,
            "localized": localized,
            "pose": pose,
            "map": active_map,
            "topics": {
                "scan_age_s": scan_age,
                "odom_age_s": odom_age,
                "amcl_age_s": amcl_age,
                "map_age_s": live_map_age,
            },
            "goal": self.goal_snapshot(),
            "mission": self.mission_snapshot(),
            "map_load": self.map_load_snapshot(),
            "map_publishers": publishers,
            "tf": tf,
            "teleop": self.teleop_snapshot(),
            "velocity": {
                "vx": odom_twist["vx"],
                "vy": odom_twist["vy"],
                "wz": odom_twist["wz"],
                "age_s": _age(now, odom_twist.get("updated_at")),
            },
            "arm": self.arm_snapshot(),
        }


def _age(now: float, then: float | None) -> float | None:
    if then is None:
        return None
    return round(max(0.0, now - then), 3)


def _stamp_age(stamp: float | None) -> float | None:
    """Age from a ROS header stamp (latched topics must not look fresh)."""
    if not stamp:
        return None
    return round(max(0.0, time.time() - stamp), 3)
