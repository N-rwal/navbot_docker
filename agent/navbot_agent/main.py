"""FastAPI application for the navbot agent."""

from __future__ import annotations

import hashlib
import logging
import math
import os
import re
import time
import uuid
from contextlib import asynccontextmanager

import uvicorn
from fastapi import APIRouter, Depends, FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import Response

from . import __version__, moded
from .auth import auth_enabled, require_token
from .controls import (
    arm_limits,
    clamp_teleop,
    gripper_block_reason,
    teleop_limits,
    validate_arm_positions,
    validate_gripper,
)
from .maps import MapError, MapIndex, occupancy_to_png
from .missions import (
    MISSION_NAME_RE,
    MissionError,
    MissionIndex,
    validate_waypoints,
)
from .models import (
    ArmGripperRequest,
    ArmInfo,
    ArmJointsRequest,
    ArmTorqueRequest,
    GoalRequest,
    MappingRequest,
    MappingStopRequest,
    MapsResponse,
    MissionExecuteRequest,
    MissionInfo,
    MissionLoopRequest,
    MissionRecord,
    MissionsResponse,
    MissionSaveRequest,
    PoseInfo,
    PoseRequest,
    StatusResponse,
    SystemInfo,
    TeleopRequest,
)
from .state import RobotState

logging.basicConfig(
    level=os.environ.get("NAVBOT_LOG_LEVEL", "INFO").upper(),
    format="%(asctime)s %(levelname)s %(name)s: %(message)s",
)
logger = logging.getLogger("navbot_agent")

START = time.monotonic()
MAPS_DIR = os.environ.get("NAVBOT_MAPS_DIR", "/data")
MISSIONS_DIR = os.environ.get(
    "NAVBOT_MISSIONS_DIR", os.path.join(MAPS_DIR, "missions"))
CACHE_DIR = os.environ.get("NAVBOT_PREVIEW_CACHE", "/tmp/navbot-previews")
ENABLE_TF = os.environ.get("NAVBOT_ENABLE_TF", "1").lower() not in (
    "0", "false", "no", "off")
NEW_MAP_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,39}$")
EXPAND_MAP_RE = re.compile(r"^(?:maps/)?[a-z0-9][a-z0-9_-]{0,39}$")


@asynccontextmanager
async def lifespan(app: FastAPI):
    state = RobotState(enable_tf=ENABLE_TF)
    state.start()
    app.state.robot = state
    app.state.maps = MapIndex(MAPS_DIR, CACHE_DIR)
    app.state.missions = MissionIndex(MISSIONS_DIR)
    logger.info(
        "navbot-agent v%s maps=%s missions=%s cache=%s auth=%s tf=%s",
        __version__, MAPS_DIR, MISSIONS_DIR, CACHE_DIR, auth_enabled(),
        ENABLE_TF)
    try:
        yield
    finally:
        state.stop()


app = FastAPI(
    title="navbot agent",
    version=__version__,
    description="HTTP/JSON facade for the navbot ROS 2 stack.",
    lifespan=lifespan,
)

_origins = [
    item.strip()
    for item in os.environ.get("NAVBOT_API_CORS_ORIGINS", "").split(",")
    if item.strip()
]
if _origins:
    app.add_middleware(
        CORSMiddleware,
        allow_origins=_origins,
        allow_credentials=True,
        allow_methods=["GET", "POST", "PUT", "DELETE", "OPTIONS"],
        allow_headers=[
            "Authorization", "Accept", "Content-Type", "If-None-Match"],
        expose_headers=["ETag"],
    )


@app.get("/api/v1/healthz")
async def healthz() -> dict:
    return {
        "ok": True,
        "version": __version__,
        "uptime_s": round(time.monotonic() - START, 3),
    }


api = APIRouter(prefix="/api/v1", dependencies=[Depends(require_token)])


@api.get("/status", response_model=StatusResponse)
async def status(request: Request) -> dict:
    snapshot = request.app.state.robot.snapshot()
    snapshot["auth_enabled"] = auth_enabled()
    snapshot["agent_version"] = __version__
    snapshot["uptime_s"] = round(time.monotonic() - START, 3)
    snapshot.setdefault("teleop", {})["limits"] = teleop_limits()
    snapshot.setdefault("arm", {})["limits"] = arm_limits()
    if snapshot.get("map") is not None:
        snapshot["map"]["name"] = request.app.state.maps.match_active(
            snapshot["map"])
    return snapshot


@api.get("/pose", response_model=PoseInfo)
async def pose(request: Request) -> dict:
    snapshot = request.app.state.robot.snapshot()
    if snapshot.get("pose") is None:
        raise HTTPException(
            status_code=503, detail="no AMCL pose received yet")
    return snapshot["pose"]


def _in_map(x: float, y: float, map_meta: dict) -> bool:
    try:
        origin = map_meta["origin"]
        width = float(map_meta["width"])
        height = float(map_meta["height"])
        resolution = float(map_meta["resolution"])
    except (KeyError, TypeError, ValueError):
        return True
    dx = x - float(origin[0])
    dy = y - float(origin[1])
    yaw = float(origin[2]) if len(origin) > 2 else 0.0
    c = math.cos(-yaw)
    s = math.sin(-yaw)
    local_x = c * dx - s * dy
    local_y = s * dx + c * dy
    eps = 1e-6
    return (
        -eps <= local_x <= width * resolution + eps
        and -eps <= local_y <= height * resolution + eps
    )


@api.post("/initialpose", status_code=202)
async def set_initial_pose(payload: PoseRequest, request: Request) -> dict:
    if not all(math.isfinite(value) for value in
               (payload.x, payload.y, payload.yaw)):
        raise HTTPException(
            status_code=400, detail="pose values must be finite")
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if snapshot.get("mode") != "navigation":
        raise HTTPException(
            status_code=409, detail="navigation mode is required")
    if snapshot.get("map") is None:
        raise HTTPException(
            status_code=409, detail="no map received yet")
    robot.request_initialpose(payload.x, payload.y, payload.yaw)
    return {"published": True}


@api.get(
    "/map/live.png",
    responses={200: {"content": {"image/png": {}}}},
)
async def live_map(request: Request) -> Response:
    robot: RobotState = request.app.state.robot
    map_meta, data = robot.live_map_snapshot()
    if not map_meta or data is None:
        raise HTTPException(status_code=503, detail="no map received yet")
    try:
        png = occupancy_to_png(
            int(map_meta["width"]), int(map_meta["height"]), data)
    except (KeyError, TypeError, ValueError, MapError) as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc
    etag = '"' + hashlib.sha1(data).hexdigest()[:16] + '"'
    if request.headers.get("if-none-match") == etag:
        return Response(status_code=304, headers={"ETag": etag})
    return Response(
        content=png,
        media_type="image/png",
        headers={"ETag": etag, "Cache-Control": "no-store"},
    )


@api.post("/goal", status_code=202)
async def set_goal(goal: GoalRequest, request: Request) -> dict:
    if goal.frame not in ("", "map"):
        raise HTTPException(status_code=400, detail="frame must be 'map'")
    if not all(math.isfinite(v) for v in (goal.x, goal.y, goal.yaw)):
        raise HTTPException(status_code=400, detail="goal values must be finite")

    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if not snapshot.get("ros_ok"):
        raise HTTPException(status_code=503, detail="ROS is not running")
    if snapshot.get("mode") != "navigation":
        raise HTTPException(
            status_code=409, detail="navigation mode is required")
    if snapshot.get("nav2_active") is not True:
        raise HTTPException(status_code=409, detail="nav2 is not active")
    if not snapshot.get("localized"):
        raise HTTPException(
            status_code=409, detail="robot is not localized (stale map->odom)")
    if (snapshot.get("mission") or {}).get("active"):
        raise HTTPException(
            status_code=409,
            detail="a mission is active; cancel it first")
    if (snapshot.get("goal") or {}).get("active"):
        raise HTTPException(
            status_code=409,
            detail="a goal is already active; cancel it first")
    if snapshot.get("map") and not _in_map(
            goal.x, goal.y, snapshot["map"]):
        raise HTTPException(
            status_code=400, detail="goal is outside the active map")
    if (snapshot.get("teleop") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="stop teleop before setting a goal")

    goal_id = uuid.uuid4().hex[:12]
    robot.request_goal(goal.x, goal.y, goal.yaw, goal.frame or "map", goal_id)
    return {"accepted": True, "goal_id": goal_id, "state": "queued"}


@api.post("/cancel", status_code=202)
@api.post("/stop", status_code=202)
async def cancel_goal(request: Request) -> dict:
    robot: RobotState = request.app.state.robot
    if not robot.ros_ok:
        raise HTTPException(status_code=503, detail="ROS is not running")
    robot.request_teleop_stop()
    snapshot = robot.snapshot()
    if (snapshot.get("mission") or {}).get("active"):
        robot.request_mission_cancel(
            (snapshot.get("mission") or {}).get("name"))
        return {"cancel_requested": True, "mission": True,
                "teleop_stopped": True}
    robot.request_cancel()
    return {"cancel_requested": True, "teleop_stopped": True}


@api.post("/teleop", status_code=202)
async def set_teleop(payload: TeleopRequest, request: Request) -> dict:
    robot: RobotState = request.app.state.robot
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
    robot.request_teleop(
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
    robot: RobotState = request.app.state.robot
    if not robot.ros_ok:
        raise HTTPException(status_code=503, detail="ROS is not running")
    robot.request_teleop_stop()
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
    robot: RobotState = request.app.state.robot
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
    robot.request_arm_joints(positions)
    return {"accepted": True, "positions": positions}


@api.post("/arm/gripper", status_code=202)
async def set_arm_gripper(payload: ArmGripperRequest,
                          request: Request) -> dict:
    robot: RobotState = request.app.state.robot
    if not robot.ros_ok:
        raise HTTPException(status_code=503, detail="ROS is not running")
    try:
        command = validate_gripper(payload.position, payload.max_effort)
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
    robot.request_arm_gripper(command["position"], command["max_effort"])
    return {"accepted": True, **command}


def _require_arm_torque(arm: dict) -> None:
    torque = arm.get("torque") or {}
    if torque.get("pending") is not None:
        raise HTTPException(
            status_code=409, detail="arm torque change is in progress")
    if torque.get("enabled") is not True:
        raise HTTPException(
            status_code=409,
            detail="arm torque is disabled; enable torque first")


@api.post("/arm/torque", status_code=202)
async def set_arm_torque(payload: ArmTorqueRequest,
                         request: Request) -> dict:
    robot: RobotState = request.app.state.robot
    if not robot.ros_ok:
        raise HTTPException(status_code=503, detail="ROS is not running")
    snapshot = robot.snapshot()
    arm = snapshot.get("arm") or {}
    if not arm.get("available"):
        raise HTTPException(status_code=503, detail="arm is not available")
    torque = arm.get("torque") or {}
    if torque.get("pending") is not None:
        raise HTTPException(
            status_code=409, detail="arm torque change is already in progress")
    robot.request_arm_torque(payload.enabled)
    return {"accepted": True, "enabled": payload.enabled, "pending": True}


@api.get("/maps", response_model=MapsResponse)
async def maps(request: Request) -> dict:
    index: MapIndex = request.app.state.maps
    return {"maps": [entry.to_dict() for entry in index.list()]}


@api.get(
    "/maps/{name:path}/preview.png",
    responses={200: {"content": {"image/png": {}}}},
)
async def preview(name: str, request: Request) -> Response:
    index: MapIndex = request.app.state.maps
    entry = index.get(name)
    if entry is None:
        raise HTTPException(status_code=404, detail="unknown map")
    if not entry.preview_available:
        raise HTTPException(
            status_code=415,
            detail="preview is only available for PGM maps")
    try:
        data, etag = index.preview_png(entry)
    except MapError as exc:
        raise HTTPException(status_code=415, detail=str(exc)) from exc
    if request.headers.get("if-none-match") == etag:
        return Response(status_code=304, headers={"ETag": etag})
    return Response(
        content=data,
        media_type="image/png",
        headers={
            "ETag": etag,
            "Cache-Control": "public, max-age=30",
        },
    )


def _moded_error(exc: "moded.ModedError") -> HTTPException:
    status = exc.status if exc.status in (400, 404, 409, 503, 504) else 502
    return HTTPException(status_code=status, detail=exc.detail)


@api.post("/maps/{name:path}/load", status_code=202)
def load_map(name: str, request: Request) -> dict:
    index: MapIndex = request.app.state.maps
    entry = index.get(name)
    if entry is None:
        raise HTTPException(status_code=404, detail="unknown map")
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if snapshot.get("mode") == "mapping":
        raise HTTPException(
            status_code=409, detail="stop mapping before switching maps")
    if (snapshot.get("mission") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active mission first")
    if (snapshot.get("goal") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active goal first")
    # Static mode with map_server up: persist the choice and hot-load it via
    # map_server (a couple of seconds, no nav2 bounce). Otherwise (nav down or
    # exploration/SLAM with no map_server) ask moded to (re)create static nav on
    # the map, which also works to bootstrap from no map.
    if robot.map_server_ready():
        try:
            prep = moded.persist_map(entry.name)
        except moded.ModedError as exc:
            raise _moded_error(exc) from exc
        robot.request_map_load(entry.name, prep["map_url"])
        return {"name": entry.name, "state": "queued", "hot": True,
                "map_url": prep["map_url"]}
    try:
        result = moded.select_map(entry.name)
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc
    return {"name": entry.name, "state": "restarting", **result}


@api.delete("/maps/{name:path}")
async def delete_map(name: str, request: Request) -> dict:
    index: MapIndex = request.app.state.maps
    entry = index.get(name)
    if entry is None:
        raise HTTPException(status_code=404, detail="unknown map")
    if entry.name == "navbot_map":
        raise HTTPException(
            status_code=409, detail="navbot_map is reserved")
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if snapshot.get("mode") == "mapping":
        raise HTTPException(
            status_code=409, detail="stop mapping before deleting maps")
    if (snapshot.get("mission") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active mission first")
    if (snapshot.get("map_load") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="a map load is already in progress")
    missions_index: MissionIndex = request.app.state.missions
    if entry.name in missions_index.maps_in_use():
        raise HTTPException(
            status_code=409,
            detail="a mission uses this map; delete its missions first")
    active = index.match_active(snapshot.get("map"))
    if active is None:
        load = snapshot.get("map_load") or {}
        if load.get("state") == "succeeded":
            active = load.get("name")
    if active == entry.name:
        raise HTTPException(
            status_code=409,
            detail="unload the active map before deleting it")
    try:
        return moded.delete_map(entry.name)
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc


def _mission_record(entry: dict) -> dict:
    return {**entry, "waypoint_count": len(entry.get("waypoints") or [])}


def _validate_mission_waypoints(entry, waypoints) -> list[dict]:
    try:
        clean = validate_waypoints(waypoints)
    except MissionError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    meta = {
        "origin": entry.origin,
        "width": entry.width,
        "height": entry.height,
        "resolution": entry.resolution,
    }
    for index, wp in enumerate(clean, start=1):
        if not _in_map(wp["x"], wp["y"], meta):
            raise HTTPException(
                status_code=400,
                detail=f"waypoint {index} is outside the map")
    return clean


@api.get("/missions", response_model=MissionsResponse)
async def missions(request: Request) -> dict:
    index: MissionIndex = request.app.state.missions
    return {"missions": [_mission_record(item) for item in index.list()]}


@api.get("/missions/{name}", response_model=MissionRecord)
async def mission_detail(name: str, request: Request) -> dict:
    index: MissionIndex = request.app.state.missions
    entry = index.get(name)
    if entry is None:
        raise HTTPException(status_code=404, detail="unknown mission")
    return _mission_record(entry)


@api.put("/missions/{name}", response_model=MissionRecord)
async def save_mission(name: str, payload: MissionSaveRequest,
                       request: Request) -> dict:
    if not MISSION_NAME_RE.fullmatch(name):
        raise HTTPException(
            status_code=400,
            detail="mission name must be lowercase letters, digits, '-' or '_'")
    maps_index: MapIndex = request.app.state.maps
    map_entry = maps_index.get(payload.map)
    if map_entry is None:
        raise HTTPException(status_code=404, detail="unknown map")
    waypoints = _validate_mission_waypoints(
        map_entry, [item.model_dump() for item in payload.waypoints])
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    active_mission = snapshot.get("mission") or {}
    if active_mission.get("active") and active_mission.get("name") == name:
        raise HTTPException(
            status_code=409,
            detail="cancel the active mission before editing it")
    try:
        result = moded.save_mission(name, map_entry.name, waypoints)
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc
    index: MissionIndex = request.app.state.missions
    entry = index.get(name)
    if entry is None:
        return {
            "name": name,
            "map": map_entry.name,
            "waypoints": waypoints,
            "waypoint_count": len(waypoints),
            "mtime": result.get("mtime"),
        }
    return _mission_record(entry)


@api.delete("/missions/{name}")
async def delete_mission(name: str, request: Request) -> dict:
    index: MissionIndex = request.app.state.missions
    entry = index.get(name)
    if entry is None:
        raise HTTPException(status_code=404, detail="unknown mission")
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    active_mission = snapshot.get("mission") or {}
    if active_mission.get("active") and active_mission.get("name") == name:
        raise HTTPException(
            status_code=409,
            detail="cancel the active mission before deleting it")
    try:
        return moded.delete_mission(name)
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc


@api.post("/missions/{name}/execute", status_code=202)
async def execute_mission(name: str, request: Request,
                          payload: MissionExecuteRequest | None = None) -> dict:
    index: MissionIndex = request.app.state.missions
    entry = index.get(name)
    if entry is None:
        raise HTTPException(status_code=404, detail="unknown mission")
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if not snapshot.get("ros_ok"):
        raise HTTPException(status_code=503, detail="ROS is not running")
    if snapshot.get("mode") != "navigation":
        raise HTTPException(
            status_code=409, detail="navigation mode is required")
    if snapshot.get("nav2_active") is not True:
        raise HTTPException(status_code=409, detail="nav2 is not active")
    if not snapshot.get("localized"):
        raise HTTPException(
            status_code=409, detail="robot is not localized (stale map->odom)")
    if (snapshot.get("mission") or {}).get("active"):
        raise HTTPException(
            status_code=409,
            detail="a mission is already active; cancel it first")
    if (snapshot.get("goal") or {}).get("active"):
        raise HTTPException(
            status_code=409,
            detail="a goal is already active; cancel it first")
    if (snapshot.get("teleop") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="stop teleop before executing a mission")
    maps_index: MapIndex = request.app.state.maps
    active_name = maps_index.match_active(snapshot.get("map"))
    if active_name is None:
        active_name = (snapshot.get("map") or {}).get("name")
    if active_name != entry["map"]:
        raise HTTPException(
            status_code=409,
            detail=f"load map {entry['map']} before running this mission")
    map_entry = maps_index.get(entry["map"])
    if map_entry is None:
        raise HTTPException(status_code=409, detail="mission map is missing")
    waypoints = _validate_mission_waypoints(map_entry, entry["waypoints"])
    loop = bool(payload.loop) if payload is not None else False
    robot.request_mission_start(
        name, entry["map"], waypoints, loop=loop)
    return {
        "accepted": True,
        "name": name,
        "map": entry["map"],
        "waypoints": len(waypoints),
        "loop": loop,
        "state": "queued",
    }


def _require_active_mission(request: Request, name: str) -> dict:
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    mission = snapshot.get("mission") or {}
    if not mission.get("active"):
        raise HTTPException(status_code=409, detail="no active mission")
    if mission.get("name") != name:
        raise HTTPException(
            status_code=409,
            detail=f"active mission is {mission.get('name')}")
    return mission


@api.post("/missions/{name}/pause", status_code=202)
async def pause_mission(name: str, request: Request) -> dict:
    mission = _require_active_mission(request, name)
    if mission.get("state") != "running":
        raise HTTPException(
            status_code=409,
            detail=f"mission is {mission.get('state')}, not running")
    request.app.state.robot.request_mission_pause(name)
    return {"accepted": True, "name": name, "state": "pausing"}


@api.post("/missions/{name}/resume", status_code=202)
async def resume_mission(name: str, request: Request) -> dict:
    mission = _require_active_mission(request, name)
    if mission.get("state") != "paused":
        raise HTTPException(
            status_code=409,
            detail=f"mission is {mission.get('state')}, not paused")
    request.app.state.robot.request_mission_resume(name)
    return {"accepted": True, "name": name, "state": "running"}


@api.post("/missions/{name}/cancel", status_code=202)
async def cancel_mission(name: str, request: Request) -> dict:
    _require_active_mission(request, name)
    request.app.state.robot.request_mission_cancel(name)
    return {"accepted": True, "name": name, "state": "canceling"}


@api.post("/missions/{name}/loop", status_code=202)
async def loop_mission(name: str, request: Request,
                       payload: MissionLoopRequest | None = None) -> dict:
    mission = _require_active_mission(request, name)
    if payload is not None and payload.loop is not None:
        loop = bool(payload.loop)
    else:
        loop = not bool(mission.get("loop"))
    request.app.state.robot.request_mission_loop(loop, name)
    return {"accepted": True, "name": name, "loop": loop}


@api.post("/mapping/start", status_code=202)
def start_mapping(payload: MappingRequest, request: Request) -> dict:
    name = payload.name.strip()
    index: MapIndex = request.app.state.maps
    if payload.expand:
        if not EXPAND_MAP_RE.fullmatch(name):
            raise HTTPException(
                status_code=400, detail="invalid map name")
        entry = index.get(name)
        if entry is None:
            raise HTTPException(status_code=404, detail="unknown map")
        if not entry.expandable:
            raise HTTPException(
                status_code=409,
                detail="this map has no RTAB-Map database to extend")
    else:
        if not NEW_MAP_RE.fullmatch(name):
            raise HTTPException(
                status_code=400,
                detail="map name must be lowercase letters, digits, '-' or '_'")
        if name == "navbot_map":
            raise HTTPException(
                status_code=409, detail="navbot_map is reserved")
        if index.get(name) is not None or index.get(f"maps/{name}") is not None:
            raise HTTPException(
                status_code=409,
                detail="a map with that name already exists")
        name = f"maps/{name}"

    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if (snapshot.get("mission") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active mission first")
    if (snapshot.get("goal") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active goal first")
    if snapshot.get("mode") == "mapping":
        raise HTTPException(
            status_code=409, detail="mapping is already active")
    try:
        result = moded.start_mapping(name, payload.expand)
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc
    return result


@api.post("/mapping/stop", status_code=202)
def stop_mapping(request: Request,
                 payload: MappingStopRequest | None = None) -> dict:
    robot: RobotState = request.app.state.robot
    try:
        result = moded.stop_mapping(payload.name if payload else None)
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc
    return result


@api.get("/mapping")
def mapping_status() -> dict:
    try:
        return moded.status()
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc


@api.post("/exploration/start", status_code=202)
def start_exploration() -> dict:
    """SLAM (RTAB-Map) + nav2 with no static map / AMCL, for exploring."""
    try:
        return moded.start_exploration()
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc


@api.post("/exploration/stop", status_code=202)
def stop_exploration() -> dict:
    """Return from exploration to static-map navigation on the active map."""
    try:
        return moded.stop_exploration()
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc


@api.get("/system/info", response_model=SystemInfo)
def system_info() -> dict:
    try:
        result = moded.system_info()
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc
    result["agent_version"] = __version__
    return result


@api.post("/system/shutdown", status_code=202)
def shutdown_host(request: Request) -> dict:
    robot: RobotState = request.app.state.robot
    snapshot = robot.snapshot()
    if (snapshot.get("mission") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active mission first")
    if (snapshot.get("goal") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="cancel the active goal first")
    if snapshot.get("mode") == "mapping":
        raise HTTPException(
            status_code=409, detail="stop mapping before shutting down")
    if (snapshot.get("map_load") or {}).get("active"):
        raise HTTPException(
            status_code=409, detail="wait for map load to finish")
    try:
        result = moded.shutdown_host()
    except moded.ModedError as exc:
        raise _moded_error(exc) from exc
    return {"accepted": True, **result}


app.include_router(api)


def main() -> None:
    host = os.environ.get("NAVBOT_API_HOST", "0.0.0.0")
    port = int(os.environ.get("NAVBOT_API_PORT", "8080"))
    log_level = os.environ.get("NAVBOT_LOG_LEVEL", "info").lower()
    uvicorn.run(
        "navbot_agent.main:app",
        host=host,
        port=port,
        log_level=log_level,
        workers=1,
        proxy_headers=False,
    )


if __name__ == "__main__":
    main()
