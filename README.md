# navbot_docker

Containerized ROS 2 Jazzy stack for the navbot: LD06 lidar, Yahboom 9-DOF IMU,
STM32 omni base, lidar ICP odometry, nav2, and RTAB-Map for SLAM/mapping.

- `navigation` (nav2 core) runs continuously and consumes `/map` + `map→odom`.
- `localization` runs the location backend: `map_server` + AMCL on a static map
  (`active_map.yaml` pointer), or RTAB-Map for exploration/mapping. Only this
  light container is recreated on mode/map switches; nav2 is not restarted.
- `agent` exposes the stack over HTTP/JSON; `navbot-moded` (host systemd helper)
  owns the `docker compose` mode/map transitions.

## Services (`compose.yaml`)

| Service | Role |
|---|---|
| `bringup` | LD06 (`/scan`), Yahboom IMU + Madgwick (`/imu/data`), STM32 motor (`/cmd_vel`), static `base_link→laser` / `base_link→imu_link` |
| `localization` | ICP odometry (`/odom`, `odom→base_link`) + backend: `map_server`+`amcl` (`slam:=false`) or RTAB-Map (`slam:=true`) |
| `navigation` | nav2 controller/planner/behavior/BT/smoother + `goal_pose_bridge` (`static_map:=false`, always on) |
| `agent` | FastAPI HTTP API on `:8080` (`navbot-agent` image) |
| `mapping` | profile `mapping`: RTAB-Map mapping session container |
| `arm` | profile `arm`: OpenManipulator-X ros2_control via FT232H (`/dev/openmanipulator`), optional/on-demand |

`navbot-moded` (host, `127.0.0.1:8091`) allowlists mapping start/stop/save, map
select/persist, exploration start/stop, and the boot-mode reconcile. The agent
has no `docker.sock`.

## TF / data flow

```
map ──(amcl | rtabmap)──► odom ──(icp | ekf)──► base_link ──► laser / imu_link
/scan ─► icp_odometry ─► /odom (+ TF, or /odom_icp -> EKF when use_ekf:=true)
data/localization/active_map.yaml ─► map_server ─► /map
PC /goal_pose ─► goal_pose_bridge ─► nav2 NavigateToPose
nav2 ─► cmd_vel_nav ─► velocity_smoother ─► /cmd_vel ─► STM32
```

All services use `network_mode: host` + `ipc: host` for DDS. `bringup` is
privileged and bind-mounts `/dev` so the udev symlinks are visible.

## Requirements

- Docker Engine + Compose v2 (aarch64 Linux).
- Device symlinks (once): `./scripts/install_udev.sh` → `/dev/mylidar` (LD06,
  CP210x), `/dev/myimu` (IMU, CH340), `/dev/openmanipulator` (FT232H arm);
  STM32 at `/dev/ttyACM0`.
- Image `navbot:jazzy` (~1.4 GB).

## Quick start

```bash
docker compose build
docker compose --profile nav up -d
docker compose ps
docker compose logs -f localization      # ICP + backend
docker compose logs -f navigation        # nav2
docker compose logs -f bringup           # lidar / imu / motors
docker compose --profile nav down
```

At boot, `navbot.service` runs `docker compose --profile nav up -d`.

Modes (nav2 stays up; only the localization/mapping container swaps):
```
static:       localization slam:=false   map_server + AMCL (active_map.yaml)
exploration:  localization slam:=true    RTAB-Map (/map, map→odom)
mapping:      --profile mapping container (RTAB-Map); nav2 keeps running
```
```bash
curl -s -XPOST -d '{"name":"maps/layer1"}' http://127.0.0.1:8091/maps/select
curl -s -XPOST http://127.0.0.1:8091/exploration/start
curl -s -XPOST http://127.0.0.1:8091/exploration/stop
```

Config/launch are bind-mounted over the image, so edits apply on
`docker compose restart <service>`; node source changes need a rebuild.

## Devices

| Symlink | Device |
|---|---|
| `/dev/mylidar` | LD06 lidar (CP210x `10c4:ea60`) |
| `/dev/myimu` | Yahboom IMU (CH340 `1a86:7523`) |
| `/dev/ttyACM0` | STM32 motor controller |
| `/dev/openmanipulator` | OpenManipulator-X DYNAMIXEL bus (FT232H `0403:6014`) |

## Robot arm (profile `arm`)

Optional OpenManipulator-X service; not started at boot. Build/start on demand:

```bash
docker compose build arm
docker compose --profile arm up -d arm
docker compose logs -f --tail=50 arm
docker compose --profile arm stop arm
```

Defaults to the active xacro (torque enabled, holds present pose, no RViz).
Set `NAVBOT_ARM_CONTROL_TYPE=open_manipulator_x_position_local_passive` in
`.env` for torque off. See [docs/ARM.md](docs/ARM.md) for calibration,
headless actions/teleop and shutdown notes.

## HTTP API (port 8080)

| Endpoint | Description |
|---|---|
| `GET /api/v1/healthz` | liveness (no auth) |
| `GET /api/v1/status` | mode, `nav2_active`, `localized`, pose, map, topic/TF ages, goal/map_load state |
| `GET /api/v1/pose` | map pose (TF-composed) |
| `GET /api/v1/maps` | map metadata + preview URL (`db`, `expandable`) |
| `GET /api/v1/maps/{name}/preview.png` | cached PGM→PNG preview |
| `POST /api/v1/maps/{name}/load` | select a map (hot-loads when static; swaps the backend otherwise) |
| `DELETE /api/v1/maps/{name}` | delete a non-active map |
| `POST /api/v1/goal` | `{x,y,yaw,frame}`; requires navigation, localized, idle |
| `POST /api/v1/cancel` (`/stop`) | cancel the active goal |
| `POST /api/v1/initialpose` | `{x,y,yaw}` → `/initialpose` |
| `GET /api/v1/map/live.png` | live `/map` as PNG |
| `GET /api/v1/mapping` | helper session/status + `active_map` |
| `POST /api/v1/mapping/start` | `{name, expand}` |
| `POST /api/v1/mapping/stop` | save the map, mark it active, return to static |
| `POST /api/v1/exploration/start`, `/stop` | RTAB-Map exploration ↔ static |
| `GET /api/v1/missions` | list missions (bound map + waypoints) |
| `GET/PUT/DELETE /api/v1/missions/{name}` | read/create/update/delete a mission |
| `POST /api/v1/missions/{name}/execute` | run waypoints in order (requires active map + localized) |
| `POST /api/v1/missions/{name}/pause`, `/resume`, `/cancel` | mission control |
| `POST /api/v1/missions/{name}/loop` | toggle/loop active mission (`{"loop": true/false}` or omit to toggle) |
| `GET /openapi.json`, `/docs` | OpenAPI schema/docs |

`mode` is `navigation`, `mapping` (helper session marker), `idle` or `unknown`.
Missions are stored as `<maps_root>/missions/<name>.json` with an ordered list
of `{x, y, yaw}` waypoints and a bound saved map; execute requires that map to
be active. Status includes `mission` state/index.
Auth is off unless `NAVBOT_API_TOKEN` is set in `.env` (gitignored); see
`.env.example`.

`navbot-moded` (host, `127.0.0.1:8091`) also allowlists mission save/delete so
the agent (data mount read-only) never needs Docker access.

## Configuration

| Path | Purpose |
|---|---|
| `compose.yaml` | services, launch args, DDS env, mounts |
| `src/navbot_docker_bringup/launch/` | per-service launches (`bringup`, `localization`, `navigation`) |
| `src/navbot_docker_bringup/config/` | `motor_params.yaml`, `imu_filter_param.yaml`, `ekf.yaml`, `nav2_params.yaml` |
| `src/navbot_goal_bridge/`, `src/stm32_omni_driver/`, `src/imu_ros2_device/`, `src/ld06/` | ROS nodes/drivers |
| `agent/navbot_agent/` | HTTP API + PGM previews |
| `scripts/navbot-moded.py`, `scripts/navbot.service`, `scripts/navbot-moded.service` | host helper + boot units |
| `docs/` | `OPERATIONS.md`, `TROUBLESHOOTING.md` |

Mode switches are env-driven (set by `navbot-moded`): `NAVBOT_SLAM`,
`NAVBOT_STATIC_MAP`, `NAVBOT_MAP_YAML`, `NAVBOT_USE_EKF`.

See [docs/OPERATIONS.md](docs/OPERATIONS.md) and
[docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md).
