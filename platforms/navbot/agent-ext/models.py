"""Request/response models for the navbot arm/teleop platform extension."""

from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field


class TeleopRequest(BaseModel):
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    ttl_ms: int | None = None


class ArmJointsRequest(BaseModel):
    positions: list[float]


class ArmGripperRequest(BaseModel):
    position: float
    max_effort: float = 10.0


class ArmTorqueRequest(BaseModel):
    enabled: bool


class ArmTorqueInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    enabled: bool = True
    pending: bool | None = None
    error: str | None = None
    age_s: float | None = None


class ArmInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    available: bool = False
    controller_ready: bool = False
    gripper_ready: bool = False
    joint_names: list[str] = Field(default_factory=list)
    positions: list[float | None] = Field(default_factory=list)
    joints: dict[str, float] = Field(default_factory=dict)
    efforts: dict[str, float] = Field(default_factory=dict)
    limits: dict | None = None
    gripper: dict | None = None
    torque: ArmTorqueInfo = Field(default_factory=ArmTorqueInfo)
    command_error: str | None = None
    command_age_s: float | None = None
    age_s: float | None = None
