"""Response models for the read-only API (OpenAPI-friendly)."""

from __future__ import annotations

from pydantic import BaseModel, ConfigDict, Field


class Vec3(BaseModel):
    x: float
    y: float
    z: float = 0.0


class Quaternion(BaseModel):
    x: float
    y: float
    z: float
    w: float


class PoseInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    frame_id: str | None = None
    stamp: float | None = None
    position: Vec3 | None = None
    orientation: Quaternion | None = None
    yaw: float | None = None
    covariance: list[float] | None = None
    age_s: float | None = None
    localized: bool = False
    source: str = "amcl"


class ActiveMap(BaseModel):
    model_config = ConfigDict(extra="allow")

    name: str | None = None
    frame_id: str | None = None
    width: int | None = None
    height: int | None = None
    resolution: float | None = None
    origin: list[float] | None = None
    load_time: float | None = None
    age_s: float | None = None


class MapInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    name: str
    yaml: str
    image: str | None = None
    resolution: float | None = None
    width: int | None = None
    height: int | None = None
    origin: list[float] | None = None
    negate: bool = False
    mtime: float | None = None
    preview_url: str | None = None
    preview_available: bool = False
    db: str | None = None
    expandable: bool = False


class MapsResponse(BaseModel):
    maps: list[MapInfo]


class TopicsInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    scan_age_s: float | None = None
    odom_age_s: float | None = None
    amcl_age_s: float | None = None
    map_age_s: float | None = None


class GoalInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    state: str = "idle"
    active: bool = False
    goal_id: str | None = None
    x: float | None = None
    y: float | None = None
    yaw: float | None = None
    frame: str = "map"
    distance_remaining: float | None = None
    result_status: int | None = None
    error: str | None = None
    age_s: float | None = None


class GoalRequest(BaseModel):
    x: float
    y: float
    yaw: float = 0.0
    frame: str = "map"


class PoseRequest(BaseModel):
    x: float
    y: float
    yaw: float = 0.0


class TeleopRequest(BaseModel):
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    ttl_ms: int | None = None


class TeleopInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    active: bool = False
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    age_s: float | None = None
    expires_in_s: float | None = None
    limits: dict | None = None


class VelocityInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    age_s: float | None = None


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


class MappingRequest(BaseModel):
    name: str
    expand: bool = False


class MappingStopRequest(BaseModel):
    name: str | None = None


class MapLoadInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    state: str = "idle"
    active: bool = False
    name: str | None = None
    error: str | None = None
    age_s: float | None = None


class MissionWaypoint(BaseModel):
    x: float
    y: float
    yaw: float = 0.0


class MissionSaveRequest(BaseModel):
    map: str
    waypoints: list[MissionWaypoint]


class MissionExecuteRequest(BaseModel):
    loop: bool = False


class MissionLoopRequest(BaseModel):
    loop: bool | None = None


class MissionInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    state: str = "idle"
    active: bool = False
    name: str | None = None
    map: str | None = None
    index: int = 0
    total: int = 0
    loop: bool = False
    distance_remaining: float | None = None
    error: str | None = None
    age_s: float | None = None


class MissionRecord(BaseModel):
    model_config = ConfigDict(extra="allow")

    name: str
    map: str
    waypoints: list[MissionWaypoint]
    waypoint_count: int = 0
    mtime: float | None = None


class MissionsResponse(BaseModel):
    missions: list[MissionRecord]


class SystemInfo(BaseModel):
    model_config = ConfigDict(extra="allow")

    hostname: str
    uptime_s: float | None = None
    kernel: str | None = None
    time: float | None = None
    agent_version: str | None = None


class StatusResponse(BaseModel):
    model_config = ConfigDict(extra="allow")

    mode: str
    ros_ok: bool
    nav2_active: bool | None = None
    localized: bool = False
    auth_enabled: bool = False
    agent_version: str
    uptime_s: float
    pose: PoseInfo | None = None
    map: ActiveMap | None = None
    topics: TopicsInfo = Field(default_factory=TopicsInfo)
    goal: GoalInfo = Field(default_factory=GoalInfo)
    mission: MissionInfo = Field(default_factory=MissionInfo)
    map_load: MapLoadInfo = Field(default_factory=MapLoadInfo)
    map_publishers: list[str] = Field(default_factory=list)
    tf: dict | None = None
    teleop: TeleopInfo = Field(default_factory=TeleopInfo)
    velocity: VelocityInfo = Field(default_factory=VelocityInfo)
    arm: ArmInfo = Field(default_factory=ArmInfo)
