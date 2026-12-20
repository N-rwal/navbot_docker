# navbot HTTP API (`navbot-agent`, port 8080)

FastAPI + one rclpy node in the `navbot-agent` container. All endpoints are
under `/api/v1` unless noted. JSON in/out; errors use `{"detail": "..."}` with
4xx/5xx status. The agent has no Docker socket; mode/map transitions that need
compose go through the host `navbot-moded` helper (`127.0.0.1:8091`).

- Base URL on the robot: `http://radxa-cubie-a7s.home.arpa:8080` (`10.10.0.75`).
- OpenAPI schema: `GET /openapi.json`; Swagger UI: `GET /docs`.
- Health (always unauthenticated): `GET /api/v1/healthz`.

## Authentication

Auth is disabled when all credential env vars are empty (trusted LAN only).
Configure in `.env` on the robot:

| Env | Auth |
|---|---|
| `NAVBOT_API_USER` + `NAVBOT_API_PASSWORD` | HTTP Basic (`Authorization: Basic ...`) |
| `NAVBOT_API_TOKEN` | Bearer token (`Authorization: Bearer ...`) |

If both are set, either is accepted. Missing/invalid credentials return `401`
with `WWW-Authenticate`. `/api/v1/healthz` is always open.

```bash
# Basic
curl -u navbot:<password> http://10.10.0.75:8080/api/v1/status
# Bearer
curl -H "Authorization: Bearer <token>" http://10.10.0.75:8080/api/v1/status
```

**Browser / WebXR clients:** if the page origin differs from the agent host,
add it to `NAVBOT_API_CORS_ORIGINS` (comma-separated, e.g.
`https://vr.local,http://10.10.0.50`). CORS allows
`GET/POST/PUT/DELETE/OPTIONS` with `Authorization`, `Content-Type`,
`Accept`, `If-None-Match`, and exposes `ETag`. With no origins configured, CORS
is off. The navui nginx proxy on the UI LXC is same-origin and injects the
Basic header server-side.

## Status and pose

### `GET /api/v1/status`

Main polling endpoint for UIs/headsets (10 Hz is fine over LAN). Returns:

| Field | Meaning |
|---|---|
| `mode` | `navigation`, `mapping`, `idle` or `unknown` |
| `ros_ok`, `nav2_active`, `localized` | ROS node alive, nav2 lifecycle active, map→odom fresh |
| `auth_enabled`, `agent_version`, `uptime_s` | agent metadata |
| `pose` | composed `map`→`base_link` pose (`position`, `orientation`, `yaw`, `age_s`, `source: tf`) |
| `map` | active `/map` metadata (`name`, `width`, `height`, `resolution`, `origin`) |
| `topics` | freshness ages: `scan_age_s`, `odom_age_s`, `amcl_age_s`, `map_age_s` |
| `goal` | current `NavigateToPose` goal state (`state`, `active`, coordinates, `distance_remaining`, `error`) |
| `mission` | active mission state (`state`, `name`, `map`, `index/total`, `loop`, `error`) |
| `map_load` | hot-load state |
| `tf` | `ok`, `map_odom_age_s`, `odom_base_link_age_s` |
| `teleop` | `active`, applied `vx/vy/wz`, `age_s`, `expires_in_s`, `limits` |
| `velocity` | odom twist `vx`, `vy`, `wz`, `age_s` (base-frame motion feedback) |
| `arm` | same shape as `GET /api/v1/arm` (see below) |

### `GET /api/v1/pose`

Returns `pose` from status; `503` if no pose has been received yet.

### `POST /api/v1/initialpose`

Body `{x, y, yaw}` (map frame). Requires `mode=navigation` and a map; publishes
`/initialpose` (AMCL re-seed). Returns `202 {"published": true}`.

## Movement: goals and missions

### `POST /api/v1/goal`

Body `{x, y, yaw?, frame?}` (`frame` must be `map`/empty). Requires ROS up,
`mode=navigation`, `nav2_active`, `localized`, no active goal/mission, and no
active teleop. Target must be inside the active map. Returns
`202 {"accepted": true, "goal_id": ..., "state": "queued"}`.

### `POST /api/v1/cancel` and `POST /api/v1/stop`

Cancels the active goal (or active mission) and stops teleop. Returns `202`.
`/stop` is an alias.

### Teleop (direct velocity)

#### `POST /api/v1/teleop`

Body `{vx, vy, wz, ttl_ms?}` (m/s, m/s, rad/s). Values are clamped to:

| Limit | Default | Env |
|---|---|---|
| `vx` | ±0.3 m/s | `NAVBOT_TELEOP_MAX_VX` |
| `vy` | ±0.3 m/s | `NAVBOT_TELEOP_MAX_VY` |
| `wz` | ±1.0 rad/s | `NAVBOT_TELEOP_MAX_WZ` |
| `ttl_ms` | 500 default, 50..2000 | `NAVBOT_TELEOP_DEFAULT_TTL_MS`, `NAVBOT_TELEOP_MAX_TTL_MS` |

The agent republishes `/cmd_vel` at 20 Hz while the command is valid and
publishes zero velocity for 1 s after expiry. Rejected with `409` while a goal
or mission is active; `503` if ROS is down. Response includes applied values
and `clamped`.

```bash
curl -u navbot:<pass> -H 'Content-Type: application/json' \
  -d '{"vx":0.1,"vy":0,"wz":0,"ttl_ms":500}' \
  http://10.10.0.75:8080/api/v1/teleop
```

> There is no twist_mux: nav2 and teleop both publish `/cmd_vel`. The API
> prevents overlap by rejecting teleop during goals/missions and blocking
> goals/missions while teleop is active, and clearing teleop on `/stop`,
> `/cancel`, goal start and mission start. Supervise motion on the robot.

#### `POST /api/v1/teleop/stop`

Publishes zero velocity and clears teleop immediately. Returns
`202 {"stopped": true}`.

### Missions

Stored in `/data/missions/<name>.json` (compose mount is read-only for the
agent; writes go through `navbot-moded`). A mission is bound to a saved map.

| Endpoint | Description |
|---|---|
| `GET /api/v1/missions` | list missions |
| `GET /api/v1/missions/{name}` | read one mission |
| `PUT /api/v1/missions/{name}` | `{map, waypoints:[{x,y,yaw}]}` create/replace |
| `DELETE /api/v1/missions/{name}` | delete a non-active mission |
| `POST /api/v1/missions/{name}/execute` | `{loop?}` run waypoints; requires active map, navigation, localized, idle, no teleop |
| `POST /api/v1/missions/{name}/pause` | pause at next waypoint boundary |
| `POST /api/v1/missions/{name}/resume` | resume paused mission |
| `POST /api/v1/missions/{name}/cancel` | cancel mission |
| `POST /api/v1/missions/{name}/loop` | `{loop?}` set/toggle loop |

## Maps and modes

| Endpoint | Description |
|---|---|
| `GET /api/v1/maps` | list maps (`name`, `yaml`, `image`, `resolution`, `width`, `height`, `origin`, `preview_url`, `db`, `expandable`) |
| `GET /api/v1/maps/{name}/preview.png` | cached PGM→PNG preview (ETag/304; `415` for non-PGM) |
| `GET /api/v1/map/live.png` | live `/map` rendered to PNG (ETag/304) |
| `POST /api/v1/maps/{name}/load` | select a map; hot-loads via map_server in static mode, else swaps backend; `202` |
| `DELETE /api/v1/maps/{name}` | delete non-active map (`navbot_map` reserved; missions using it block) |
| `GET /api/v1/mapping` | `navbot-moded` status + active map |
| `POST /api/v1/mapping/start` | `{name, expand?}` start a mapping session |
| `POST /api/v1/mapping/stop` | `{name?}` save map, mark active, return to static |
| `POST /api/v1/exploration/start` | RTAB-Map exploration (no static map/AMCL) |
| `POST /api/v1/exploration/stop` | return to static navigation on active map |

## Arm (OpenManipulator-X, optional `navbot-arm`)

The arm runs in its own container (`navbot-arm`, profile `arm`) on the same
DDS network. `navbot-arm.service` starts it at boot only if
`/dev/openmanipulator` exists. All arm endpoints return `503` when ROS is down
or the arm is not available; `/arm/joints` validates finite values and bounds.

### `GET /api/v1/arm`

Returns arm telemetry (also embedded in `/status` `arm`):

```json
{
  "available": true,
  "controller_ready": true,
  "gripper_ready": true,
  "joint_names": ["joint1", "joint2", "joint3", "joint4"],
  "positions": [3.126, -1.667, 1.506, 0.225],
  "joints": {
    "gripper_left_joint": 0.015, "joint1": 3.126,
    "joint2": -1.667, "joint3": 1.506, "joint4": 0.225
  },
  "efforts": {
    "gripper_left_joint": 0.0, "joint1": 65531.0,
    "joint2": 3.0, "joint3": 65483.0, "joint4": 65498.0
  },
  "limits": {
    "joints": {
      "joint1": [-3.141592653589793, 3.141592653589793],
      "joint2": [-1.75, 1.75],
      "joint3": [-1.6, 1.6],
      "joint4": [-1.8, 2.1]
    },
    "gripper": [-0.011, 0.02]
  },
  "gripper": {
    "position": 0.015,
    "effort": 0.0,
    "state": "succeeded",
    "target": 0.015,
    "error": null,
    "stalled": false,
    "reached_goal": true,
    "result_position": 0.01498,
    "result_effort": 1.0,
    "age_s": 0.5
  },
  "torque": {"enabled": true, "pending": null, "error": null, "age_s": 0.1},
  "command_error": null,
  "command_age_s": 0.2,
  "age_s": 0.01
}
```

Notes:

- `positions` order is `joint1..joint4` (radians); `joints` also includes
  `gripper_left_joint` (metres).
- Limits are soft API limits: URDF limits with a small margin so the arm's
  real parked/calibrated pose can be read and echoed back without rejection.
- `efforts` comes from `/joint_states` `effort` (DYNAMIXEL Present Load raw
  values; the XL430 gripper has no Present Current register, so treat this as
  relative load, not calibrated Nm). Continuous update at 100 Hz.
- `gripper.effort` is the measured joint effort from `/joint_states` (XL430
  Present Load; 0 at rest, relative/raw units). `gripper.result_effort` is the
  controller's action result `effort` field: for this position-based
  `GripperActionController` it is derived from the commanded `max_effort`
  (can lag / be 0 on an immediate success), not a measured force. Use
  `effort` + `stalled`/`reached_goal` + `position` for headset feedback; if a
  calibrated force is needed later, read the DYNAMIXEL Present Load register
  directly via the hardware interface.

### `POST /api/v1/arm/joints`

Body `{"positions": [j1, j2, j3, j4]}` (radians, 4 numbers). Validates finite
values and soft limits, then publishes a one-point `JointTrajectory` on
`/arm_controller/joint_trajectory` (same stream the ROBOTIS teleop uses). Good
for high-rate VR/streaming position updates. Returns
`202 {"accepted": true, "positions": [...]}`.

```bash
curl -u navbot:<pass> -H 'Content-Type: application/json' \
  -d '{"positions":[0.0,0.0,0.0,0.0]}' \
  http://10.10.0.75:8080/api/v1/arm/joints
```

### `POST /api/v1/arm/torque`

Body `{"enabled": true | false}`. Toggles torque on all five DYNAMIXEL servos
via `/dynamixel_hardware_interface/set_dxl_torque` (SetBool). Returns
`202 {"accepted": true, "enabled": <bool>, "pending": true}`; poll
`GET /api/v1/arm` → `torque.enabled` / `torque.pending` / `torque.error`.
While a change is pending or torque is disabled, `POST /arm/joints` and
`POST /arm/gripper` return `409`.

- `enabled: false` releases the arm (it will drop/collapse under gravity;
  support it or catch it). `enabled: true` re-syncs commands to the current
  hand-moved pose before enabling, so it holds position without snapping.
- `torque.enabled` is tracked by the agent (the hardware `dxl_state`
  `torque_state` field is not reliable here). An arm container restart resets
  it to `true` (active xacro boots with torque on).

### `POST /api/v1/arm/gripper`

Body `{"position": <metres>, "max_effort": <optional, default 10>}`. Position
range `-0.011..0.02` m (closed ≈ `-0.010`). Sends a `GripperCommand` action goal
to `/gripper_controller/gripper_cmd`; a newer request preempts the active goal.
Result fields update `arm.gripper.stalled`, `reached_goal`, `result_position`,
`result_effort`. If the measured signed gripper effort reaches
`NAVBOT_GRIPPER_CRITICAL_EFFORT` (default `250` raw Present Load), commands
that push further in the current direction are rejected with `409`; back-off
commands (toward open) are still allowed.

```bash
curl -u navbot:<pass> -H 'Content-Type: application/json' \
  -d '{"position":0.015,"max_effort":10}' \
  http://10.10.0.75:8080/api/v1/arm/gripper
```

## System

| Endpoint | Description |
|---|---|
| `GET /api/v1/system/info` | hostname, uptime, kernel, time, agent version |
| `POST /api/v1/system/shutdown` | shutdown host (`202`); blocked during active goal/mission/mapping/map load |

## Camera stream

The camera is not served by the robot agent; see `docs/CAMERA.md` for the
navui CT go2rtc endpoints (MSE/WebRTC) and on-demand behavior.

## Common status codes

| Code | Meaning |
|---|---|
| `400` | invalid body/frame/values/out-of-map/out-of-limits |
| `401` | missing/invalid credentials |
| `404` | unknown map/mission |
| `409` | wrong mode, not localized, active goal/mission/teleop, busy |
| `415` | preview unsupported for map format |
| `503` | ROS/agent dependency not running (nav2, moded, arm) |
