"""Navbot-specific agent extension: teleop and OpenManipulator-X arm API.

Mounted read-only into the agent container at navbot_agent/platform_ext by
platforms/navbot/compose.override.yaml. Core detects it on import and wires
its commands, snapshot extras, motion guards, and HTTP routes.
"""

from __future__ import annotations

import logging
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from fastapi import HTTPException, Request
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .controls import (
    ARM_JOINT_NAMES,
    GRIPPER_JOINT,
    arm_limits,
    clamp_teleop,
    gripper_block_reason,
    teleop_limits,
    validate_arm_positions,
    validate_gripper,
)
from .models import (
    ArmGripperRequest,
    ArmInfo,
    ArmJointsRequest,
    ArmTorqueRequest,
    TeleopRequest,
)

logger = logging.getLogger(__name__)


def _age(now: float, then: float | None) -> float | None:
    if then is None:
        return None
    return round(max(0.0, now - then), 3)


def _stamp(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


class StateExtension:
    def __init__(self, robot):
        self._robot = robot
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

    # -- core hooks --------------------------------------------------------
    def block_reason(self, action: str) -> str | None:
        now = time.monotonic()
        with self._robot._lock:
            teleop = self._teleop
            expires_at = teleop.get("expires_at")
            active = bool(
                teleop.get("active") and expires_at is not None
                and now < float(expires_at))
        if not active:
            return None
        if action == "mission":
            return "stop teleop before executing a mission"
        return "stop teleop before setting a goal"

    def on_cancel(self) -> dict:
        now = time.monotonic()
        with self._robot._lock:
            self._clear_teleop_locked(now)
        return {"teleop_stopped": True}

    def snapshot(self) -> dict:
        teleop = self.teleop_snapshot()
        teleop["limits"] = teleop_limits()
        arm = self.arm_snapshot()
        arm["limits"] = arm_limits()
        return {"teleop": teleop, "arm": arm}

    def clear_teleop(self, now: float) -> None:
        self._clear_teleop_locked(now)

    # -- teleop ------------------------------------------------------------
    def request_teleop(self, vx: float, vy: float, wz: float,
                       ttl_s: float) -> None:
        now = time.monotonic()
        with self._robot._lock:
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
        with self._robot._lock:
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
        with self._robot._lock:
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
        with self._robot._lock:
            teleop = dict(self._teleop)
        expires_at = teleop.get("expires_at")
        active = bool(
            teleop.get("active") and expires_at is not None
            and now < float(expires_at))
        return {
            "active": active,
            "vx": teleop["vx"] if active else 0.0,
            "vy": teleop["vy"] if active else 0.0,
            "wz": teleop["wz"] if active else 0.0,
            "age_s": _age(now, teleop.get("updated_at")),
            "expires_in_s": (
                round(max(0.0, float(expires_at) - now), 3)
                if active else None),
        }

    # -- arm ---------------------------------------------------------------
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
        with self._robot._lock:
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

    def set_arm_ready(self, controller_ready: bool,
                      gripper_ready: bool) -> None:
        with self._robot._lock:
            self._arm["controller_ready"] = bool(controller_ready)
            self._arm["gripper_ready"] = bool(gripper_ready)

    def set_arm_command(self, error: str | None = None) -> None:
        with self._robot._lock:
            self._arm["command_error"] = error
            self._arm["command_updated_at"] = time.monotonic()

    def set_gripper(self, state: str, position: float | None = None,
                    error: str | None = None) -> None:
        with self._robot._lock:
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
        with self._robot._lock:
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
        with self._robot._lock:
            torque = self._arm["torque"]
            torque.update({
                "pending": bool(enabled),
                "error": None,
                "updated_at": now,
            })
        self._robot._commands.put(("arm_torque", {"enabled": bool(enabled)}))

    def finish_arm_torque(self, enabled: bool, success: bool,
                          message: str = "") -> None:
        now = time.monotonic()
        with self._robot._lock:
            torque = self._arm["torque"]
            torque["pending"] = None
            torque["updated_at"] = now
            if success:
                torque["enabled"] = bool(enabled)
                torque["error"] = None
            else:
                torque["error"] = message or "torque service failed"

    def request_arm_joints(self, positions: list[float]) -> None:
        self._robot._commands.put(
            ("arm_joints", {"positions": list(positions)}))

    def request_arm_gripper(self, position: float,
                            max_effort: float) -> None:
        now = time.monotonic()
        with self._robot._lock:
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
        self._robot._commands.put(("arm_gripper", {
            "position": float(position),
            "max_effort": float(max_effort),
        }))

    def arm_snapshot(self) -> dict:
        now = time.monotonic()
        with self._robot._lock:
            arm = {
                **self._arm,
                "joints": dict(self._arm.get("joints") or {}),
                "efforts": dict(self._arm.get("efforts") or {}),
                "gripper": dict(self._arm.get("gripper") or {}),
                "torque": dict(self._arm.get("torque") or {}),
            }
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
        gripper_position = joints.get(
            GRIPPER_JOINT, gripper.get("position"))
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
            "limits": arm_limits(),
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


class NodeExtension:
    def __init__(self, node, state):
        self._node = node
        self._state_ext: StateExtension = state._ext
        self._gripper_handle = None
        self._gripper_pending: dict | None = None

        self._arm_traj_pub = node.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10)
        node.create_subscription(
            JointState, "/joint_states", self._state_ext.on_joint_state, 10)
        self._gripper_client = ActionClient(
            node, GripperCommand, "/gripper_controller/gripper_cmd")
        self._torque_client = node.create_client(
            SetBool, "/dynamixel_hardware_interface/set_dxl_torque")
        node.create_timer(0.05, self._teleop_tick)
        node.create_timer(1.0, self._poll_arm)

    def handle_command(self, kind: str, payload: dict) -> None:
        if kind == "arm_joints":
            self._publish_arm_joints(payload)
        elif kind == "arm_gripper":
            self._send_arm_gripper(payload)
        elif kind == "arm_torque":
            self._send_arm_torque(payload)
        else:
            logger.debug("ignoring unknown command %s", kind)

    def _teleop_tick(self) -> None:
        try:
            publish, vx, vy, wz = self._state_ext.teleop_command(
                time.monotonic())
            if not publish:
                return
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.linear.z = 0.0
            msg.angular.x = 0.0
            msg.angular.y = 0.0
            msg.angular.z = float(wz)
            self._node._cmd_vel_pub.publish(msg)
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
        self._state_ext.set_arm_ready(controller_ready, gripper_ready)

    # -- arm commands ------------------------------------------------------
    def _publish_arm_joints(self, payload: dict) -> None:
        positions = list(payload.get("positions") or [])
        try:
            if self._arm_traj_pub.get_subscription_count() <= 0:
                self._state_ext.set_arm_command(
                    error="arm controller is not listening")
                return
            msg = JointTrajectory()
            msg.joint_names = list(ARM_JOINT_NAMES)
            point = JointTrajectoryPoint()
            point.positions = [float(value) for value in positions]
            point.time_from_start.sec = 0
            point.time_from_start.nanosec = 0
            msg.points.append(point)
            self._arm_traj_pub.publish(msg)
            self._state_ext.set_arm_command(error=None)
        except Exception as exc:
            logger.exception("failed to publish arm trajectory")
            self._state_ext.set_arm_command(error=f"publish failed: {exc}")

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
                self._state_ext.set_gripper(
                    state="rejected", position=payload.get("position"),
                    error="gripper action server not ready")
                return
            goal = GripperCommand.Goal()
            goal.command.position = float(payload["position"])
            goal.command.max_effort = float(payload.get("max_effort", 10.0))
            self._state_ext.set_gripper(
                state="sending", position=goal.command.position, error=None)
            future = self._gripper_client.send_goal_async(goal)
            future.add_done_callback(self._on_gripper_goal_response)
        except Exception as exc:
            logger.exception("failed to send gripper goal")
            self._state_ext.set_gripper(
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
            self._state_ext.set_gripper(
                state="failed", error=f"goal response failed: {exc}")
            self._flush_gripper_pending()
            return
        if not handle.accepted:
            self._gripper_handle = None
            self._state_ext.set_gripper(
                state="rejected",
                error="gripper controller rejected the goal")
            self._flush_gripper_pending()
            return
        self._gripper_handle = handle
        self._state_ext.set_gripper(state="active", error=None)
        handle.get_result_async().add_done_callback(self._on_gripper_result)

    def _on_gripper_result(self, future) -> None:
        self._gripper_handle = None
        try:
            wrapped = future.result()
            status = int(wrapped.status)
        except Exception as exc:
            self._state_ext.set_gripper(
                state="failed", error=f"result failed: {exc}")
            self._flush_gripper_pending()
            return
        result = getattr(wrapped, "result", None)
        if result is not None:
            self._state_ext.set_gripper_result(
                position=getattr(result, "position", None),
                effort=getattr(result, "effort", None),
                stalled=getattr(result, "stalled", None),
                reached_goal=getattr(result, "reached_goal", None))
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._state_ext.set_gripper(state="succeeded", error=None)
        elif status == GoalStatus.STATUS_CANCELED:
            self._state_ext.set_gripper(state="canceled", error=None)
        elif status == GoalStatus.STATUS_ABORTED:
            self._state_ext.set_gripper(
                state="failed", error="gripper controller aborted the goal")
        else:
            self._state_ext.set_gripper(
                state="finished", error=f"goal finished with status {status}")
        self._flush_gripper_pending()

    def _send_arm_torque(self, payload: dict) -> None:
        enabled = bool(payload.get("enabled"))
        try:
            if not self._torque_client.service_is_ready():
                self._state_ext.finish_arm_torque(
                    enabled, False, "torque service not available")
                return
            request = SetBool.Request()
            request.data = enabled
            future = self._torque_client.call_async(request)
            future.add_done_callback(
                lambda fut: self._on_arm_torque_result(enabled, fut))
        except Exception as exc:
            logger.exception("failed to call torque service")
            self._state_ext.finish_arm_torque(
                enabled, False, f"torque service call failed: {exc}")

    def _on_arm_torque_result(self, enabled: bool, future) -> None:
        try:
            response = future.result()
            self._state_ext.finish_arm_torque(
                enabled, bool(response.success), str(response.message))
        except Exception as exc:
            self._state_ext.finish_arm_torque(
                enabled, False, f"torque service failed: {exc}")


def register_routes(api) -> None:
    @api.post("/teleop", status_code=202)
    async def set_teleop(payload: TeleopRequest, request: Request) -> dict:
        robot = request.app.state.robot
        if not robot.ros_ok:
            raise HTTPException(status_code=503, detail="ROS is not running")
        snapshot = robot.snapshot()
        if (snapshot.get("goal") or {}).get("active") or \
                (snapshot.get("mission") or {}).get("active"):
            raise HTTPException(
                status_code=409,
                detail="cancel the active goal or mission before teleop")
        try:
            cmd = clamp_teleop(
                payload.vx, payload.vy, payload.wz, payload.ttl_ms)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        robot._ext.request_teleop(
            cmd["vx"], cmd["vy"], cmd["wz"], cmd["ttl_ms"] / 1000.0)
        return {
            "accepted": True,
            "vx": cmd["vx"],
            "vy": cmd["vy"],
            "wz": cmd["wz"],
            "ttl_ms": cmd["ttl_ms"],
            "clamped": cmd["clamped"],
        }

    @api.post("/teleop/stop", status_code=202)
    async def stop_teleop(request: Request) -> dict:
        robot = request.app.state.robot
        if not robot.ros_ok:
            raise HTTPException(status_code=503, detail="ROS is not running")
        robot._ext.request_teleop_stop()
        return {"stopped": True}

    @api.get("/arm", response_model=ArmInfo)
    async def arm_status(request: Request) -> dict:
        snapshot = request.app.state.robot.snapshot()
        arm = dict(snapshot.get("arm") or {})
        arm["limits"] = arm_limits()
        return arm

    @api.post("/arm/joints", status_code=202)
    async def set_arm_joints(payload: ArmJointsRequest,
                             request: Request) -> dict:
        robot = request.app.state.robot
        if not robot.ros_ok:
            raise HTTPException(status_code=503, detail="ROS is not running")
        try:
            positions = validate_arm_positions(payload.positions)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        snapshot = robot.snapshot()
        arm = snapshot.get("arm") or {}
        if not arm.get("available"):
            raise HTTPException(status_code=503, detail="arm is not available")
        _require_arm_torque(arm)
        robot._ext.request_arm_joints(positions)
        return {"accepted": True, "positions": positions}

    @api.post("/arm/gripper", status_code=202)
    async def set_arm_gripper(payload: ArmGripperRequest,
                              request: Request) -> dict:
        robot = request.app.state.robot
        if not robot.ros_ok:
            raise HTTPException(status_code=503, detail="ROS is not running")
        try:
            command = validate_gripper(
                payload.position, payload.max_effort)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        snapshot = robot.snapshot()
        arm = snapshot.get("arm") or {}
        if not arm.get("available"):
            raise HTTPException(status_code=503, detail="arm is not available")
        if not arm.get("gripper_ready"):
            raise HTTPException(
                status_code=503, detail="gripper controller is not ready")
        _require_arm_torque(arm)
        gripper = arm.get("gripper") or {}
        block_reason = gripper_block_reason(
            gripper.get("position"),
            command["position"],
            gripper.get("target"),
            gripper.get("effort"),
        )
        if block_reason:
            raise HTTPException(status_code=409, detail=block_reason)
        robot._ext.request_arm_gripper(
            command["position"], command["max_effort"])
        return {"accepted": True, **command}

    @api.post("/arm/torque", status_code=202)
    async def set_arm_torque(payload: ArmTorqueRequest,
                             request: Request) -> dict:
        robot = request.app.state.robot
        if not robot.ros_ok:
            raise HTTPException(status_code=503, detail="ROS is not running")
        snapshot = robot.snapshot()
        arm = snapshot.get("arm") or {}
        if not arm.get("available"):
            raise HTTPException(status_code=503, detail="arm is not available")
        torque = arm.get("torque") or {}
        if torque.get("pending") is not None:
            raise HTTPException(
                status_code=409,
                detail="arm torque change is already in progress")
        robot._ext.request_arm_torque(payload.enabled)
        return {"accepted": True, "enabled": payload.enabled, "pending": True}


def _require_arm_torque(arm: dict) -> None:
    torque = arm.get("torque") or {}
    if torque.get("pending") is not None:
        raise HTTPException(
            status_code=409, detail="arm torque change is in progress")
    if torque.get("enabled") is not True:
        raise HTTPException(
            status_code=409,
            detail="arm torque is disabled; enable torque first")
