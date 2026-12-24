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
| `velocity` | odom twist `vx`, `vy`, `wz`, `age_s` (base-frame motion feedback) |

### `GET /api/v1/pose`

Returns `pose` from status; `503` if no pose has been received yet.

### `POST /api/v1/initialpose`

Body `{x, y, yaw}` (map frame). Requires `mode=navigation` and a map; publishes
`/initialpose` (AMCL re-seed). Returns `202 {"published": true}`.

## Movement: goals and missions

### `POST /api/v1/goal`

Body `{x, y, yaw?, frame?}` (`frame` must be `map`/empty). Requires ROS up,
`mode=navigation`, `nav2_active`, `localized`, and no active goal/mission.
Target must be inside the active map. Returns
`202 {"accepted": true, "goal_id": ..., "state": "queued"}`.

### `POST /api/v1/cancel` and `POST /api/v1/stop`

Cancels the active goal (or active mission). Returns `202`. `/stop` is an alias.

### Missions

Stored in `/data/missions/<name>.json` (compose mount is read-only for the
agent; writes go through `navbot-moded`). A mission is bound to a saved map.

| Endpoint | Description |
|---|---|
| `GET /api/v1/missions` | list missions |
| `GET /api/v1/missions/{name}` | read one mission |
| `PUT /api/v1/missions/{name}` | `{map, waypoints:[{x,y,yaw}]}` create/replace |
| `DELETE /api/v1/missions/{name}` | delete a non-active mission |
| `POST /api/v1/missions/{name}/execute` | `{loop?}` run waypoints; requires active map, navigation, localized, idle |
| `POST /api/v1/missions/{name}/pause` | pause at next waypoint boundary |
| `POST /api/v1/missions/{name}/resume` | resume paused mission |
| `POST /api/v1/missions/{name}/cancel` | cancel mission |
| `POST /api/v1/missions/{name}/loop` | `{loop?}` set/toggle loop |

## Maps and modes

| Endpoint | Description |
|---|---|
| `GET /api/v1/maps` | list maps (`name`, `yaml`, `image`, `resolution`, `width`, `height`, `origin`, `preview_url`, `db`, `expandable`) |
| `GET /api/v1/maps/{name}/preview.png` | cached PGM→PNG preview (ETag/304; `415` for non-PGM) |
| `GET /api/v1/maps/{name}/bundle` | deterministic `.tar.gz` bundle (yaml + image + optional `.db` + manifest/hash) for `maps/<name>` |
| `PUT /api/v1/maps/{name}/bundle` | import a map bundle as `maps/<name>` (fails if map exists, active or mapping) |
| `GET /api/v1/map/live.png` | live `/map` rendered to PNG (ETag/304) |
| `POST /api/v1/maps/{name}/load` | select a map; hot-loads via map_server in static mode, else swaps backend; `202` |
| `DELETE /api/v1/maps/{name}` | delete non-active map (`navbot_map` reserved; missions using it block) |
| `GET /api/v1/mapping` | `navbot-moded` status + active map |
| `POST /api/v1/mapping/start` | `{name, expand?}` start a mapping session |
| `POST /api/v1/mapping/stop` | `{name?}` save map, mark active, return to static |
| `POST /api/v1/exploration/start` | RTAB-Map exploration (no static map/AMCL) |
| `POST /api/v1/exploration/stop` | return to static navigation on active map |

## System

| Endpoint | Description |
|---|---|
| `GET /api/v1/system/info` | hostname, uptime, kernel, time, agent version |
| `POST /api/v1/system/shutdown` | shutdown host (`202`); blocked during active goal/mission/mapping/map load |

## Camera stream

The robot agent does not serve cameras. The navui gateway stores per-robot
camera URLs and registers dynamic go2rtc streams (`navui_cam_<id>`); the UI
plays them via the CT `/cam/stream.html?src=...&mode=mse` proxy.

## Common status codes

| Code | Meaning |
|---|---|
| `400` | invalid body/frame/values/out-of-map/out-of-limits |
| `401` | missing/invalid credentials |
| `404` | unknown map/mission |
| `409` | wrong mode, not localized, active goal/mission, busy |
| `415` | preview unsupported for map format |
| `503` | ROS/agent dependency not running (nav2, moded) |
