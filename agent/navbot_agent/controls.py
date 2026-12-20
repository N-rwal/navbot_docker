"""Pure validation/clamping helpers for teleop and arm commands."""

from __future__ import annotations

import math
import os

ARM_JOINT_NAMES = ("joint1", "joint2", "joint3", "joint4")
# Soft API limits: URDF limits with a small margin so the arm's actual parked
# / calibration-offset pose can be read and echoed back without rejection.
ARM_JOINT_LIMITS = {
    "joint1": (-math.pi, math.pi),
    "joint2": (-1.75, 1.75),
    "joint3": (-1.6, 1.6),
    "joint4": (-1.8, 2.1),
}
GRIPPER_JOINT = "gripper_left_joint"
GRIPPER_LIMITS = (-0.011, 0.02)

DEFAULT_TELEOP_MAX_VX = 0.3
DEFAULT_TELEOP_MAX_VY = 0.3
DEFAULT_TELEOP_MAX_WZ = 1.0
DEFAULT_TELEOP_TTL_MS = 500
DEFAULT_TELEOP_MAX_TTL_MS = 2000
MIN_TELEOP_TTL_MS = 50


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        value = float(raw)
    except ValueError:
        return default
    return value if math.isfinite(value) and value > 0 else default


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name, "").strip()
    if not raw:
        return default
    try:
        value = int(raw)
    except ValueError:
        return default
    return value if value > 0 else default


def teleop_limits() -> dict:
    return {
        "max_vx": _env_float("NAVBOT_TELEOP_MAX_VX", DEFAULT_TELEOP_MAX_VX),
        "max_vy": _env_float("NAVBOT_TELEOP_MAX_VY", DEFAULT_TELEOP_MAX_VY),
        "max_wz": _env_float("NAVBOT_TELEOP_MAX_WZ", DEFAULT_TELEOP_MAX_WZ),
        "default_ttl_ms": _env_int(
            "NAVBOT_TELEOP_DEFAULT_TTL_MS", DEFAULT_TELEOP_TTL_MS),
        "max_ttl_ms": _env_int(
            "NAVBOT_TELEOP_MAX_TTL_MS", DEFAULT_TELEOP_MAX_TTL_MS),
    }


def clamp_teleop(vx: float, vy: float, wz: float,
                 ttl_ms: int | None = None) -> dict:
    limits = teleop_limits()
    values = (vx, vy, wz)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("teleop values must be finite")
    max_ttl = max(MIN_TELEOP_TTL_MS, int(limits["max_ttl_ms"]))
    if ttl_ms is None:
        ttl = int(limits["default_ttl_ms"])
    else:
        ttl = int(ttl_ms)
    ttl = max(MIN_TELEOP_TTL_MS, min(max_ttl, ttl))
    clamped = False
    out = []
    for value, key in (
            (vx, "max_vx"), (vy, "max_vy"), (wz, "max_wz")):
        limit = float(limits[key])
        bounded = max(-limit, min(limit, value))
        if bounded != value:
            clamped = True
        out.append(bounded)
    return {
        "vx": out[0],
        "vy": out[1],
        "wz": out[2],
        "ttl_ms": ttl,
        "clamped": clamped,
        "limits": limits,
    }


def validate_arm_positions(positions) -> list[float]:
    try:
        values = [float(value) for value in positions]
    except (TypeError, ValueError) as exc:
        raise ValueError("positions must be four numbers") from exc
    if len(values) != len(ARM_JOINT_NAMES):
        raise ValueError(
            f"positions must have {len(ARM_JOINT_NAMES)} joints")
    clean = []
    for name, value in zip(ARM_JOINT_NAMES, values):
        if not math.isfinite(value):
            raise ValueError(f"{name} position must be finite")
        low, high = ARM_JOINT_LIMITS[name]
        if value < low - 1e-6 or value > high + 1e-6:
            raise ValueError(
                f"{name} position {value} outside [{low}, {high}]")
        clean.append(max(low, min(high, value)))
    return clean


def validate_gripper(position: float, max_effort: float = 10.0) -> dict:
    try:
        pos = float(position)
        effort = float(max_effort)
    except (TypeError, ValueError) as exc:
        raise ValueError("gripper values must be numbers") from exc
    if not math.isfinite(pos) or not math.isfinite(effort):
        raise ValueError("gripper values must be finite")
    low, high = GRIPPER_LIMITS
    if pos < low - 1e-6 or pos > high + 1e-6:
        raise ValueError(
            f"gripper position {pos} outside [{low}, {high}]")
    if effort <= 0 or effort > 100:
        raise ValueError("max_effort must be in (0, 100]")
    return {"position": max(low, min(high, pos)), "max_effort": effort}


def arm_limits() -> dict:
    return {
        "joints": {
            name: list(ARM_JOINT_LIMITS[name])
            for name in ARM_JOINT_NAMES
        },
        "gripper": list(GRIPPER_LIMITS),
    }
