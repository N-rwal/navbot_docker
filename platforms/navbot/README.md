# navbot_docker

Containerized ROS 2 Jazzy stack for the navbot: LD06 lidar, Yahboom 9-DOF IMU,
STM32 omni base, lidar ICP odometry, nav2, and RTAB-Map for SLAM/mapping.

- `navigation` (nav2 core) runs continuously and consumes `/map` + `map→odom`.
- `localization` runs the location backend: `map_server` + AMCL on a static map
  (`active_map.yaml` pointer), or RTAB-Map for exploration/mapping. Only this
  light container is recreated on mode/map switches; nav2 is not restarted.
- `agent` exposes the stack over HTTP/JSON; `navbot-moded` (host systemd helper)
  owns the `./nb` mode/map transitions.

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
- Device symlinks (once): `./platforms/navbot/scripts/install_udev.sh` → `/dev/mylidar` (LD06,
  CP210x), `/dev/myimu` (IMU, CH340), `/dev/openmanipulator` (FT232H arm);
  STM32 at `/dev/ttyACM0`.
- Image `navbot:jazzy` (~1.4 GB).

## Submodule

The LD06 driver is a submodule (`platforms/navbot/ros/src/ld06` →
`N-rwal/ld06`, public HTTPS):

```bash
git clone --recurse-submodules git@github.com:N-rwal/navbot_docker.git
# or, in an existing checkout:
git submodule update --init platforms/navbot/ros/src/ld06
```

It is compiled into the image; bumping the submodule pointer needs `./nb build`.

## Quick start

```bash
./nb build
./nb --profile nav up -d
./nb ps
./nb logs -f localization      # ICP + backend
./nb logs -f navigation        # nav2
./nb logs -f bringup           # lidar / imu / motors
./nb --profile nav down
```

At boot, `navbot.service` runs `./nb --profile nav up -d`.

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
`./nb restart <service>`; node source changes need a rebuild.

## Devices

| Symlink | Device |
|---|---|
| `/dev/mylidar` | LD06 lidar (CP210x `10c4:ea60`) |
| `/dev/myimu` | Yahboom IMU (CH340 `1a86:7523`) |
| `/dev/ttyACM0` | STM32 motor controller |
| `/dev/openmanipulator` | OpenManipulator-X DYNAMIXEL bus (FT232H `0403:6014`) |

## Robot arm (profile `arm`)

Optional OpenManipulator-X service. Build/start on demand:

```bash
./nb build arm
./nb --profile arm up -d arm
./nb logs -f --tail=50 arm
./nb --profile arm stop arm
```

`navbot-arm.service` starts it at boot only when `/dev/openmanipulator` exists
(the FT232H bridge is present); otherwise it skips cleanly. It is also exposed
through the agent API (`GET /api/v1/arm`, `POST /api/v1/arm/joints`,
`POST /api/v1/arm/gripper`).

Defaults to the active xacro (torque enabled, holds present pose, no RViz).
Set `NAVBOT_ARM_CONTROL_TYPE=open_manipulator_x_position_local_passive` in
`.env` for torque off. See [docs/ARM.md](docs/ARM.md) for calibration,
headless actions/teleop and shutdown notes.

## HTTP API (port 8080)

Full endpoint reference (auth, status, teleop, goals/missions, maps, arm,
system, examples, error codes): **[docs/API.md](docs/API.md)**.

- `navbot-agent` FastAPI server: `/api/v1/*`; health at `/api/v1/healthz`
  (always open). OpenAPI at `/openapi.json` and `/docs`.
- Auth: HTTP Basic (`NAVBOT_API_USER` + `NAVBOT_API_PASSWORD`) and/or Bearer
  (`NAVBOT_API_TOKEN`) in `.env`; disabled when all are empty. The navui nginx
  proxy injects Basic credentials server-side. Set `NAVBOT_API_CORS_ORIGINS`
  for browser/WebXR clients on another origin.
- Movement: navigation `/goal` + missions, plus direct `/teleop` velocity
  (TTL watchdog, clamped limits, rejected during goals/missions).
- Arm: `GET /arm`, `POST /arm/joints` (streaming joint positions),
  `POST /arm/gripper` (action; effort/load + stalled/reached_goal feedback),
  `POST /arm/torque` (enable/disable all-servo torque; disabled gates motion).
- Status includes `teleop`, `velocity` (odom twist) and `arm` (joints, raw
  efforts, gripper state).

`navbot-moded` (host, `127.0.0.1:8091`) allowlists mission save/delete so the
agent (data mount read-only) never needs Docker access.

## Camera streaming

Camera video is served by go2rtc on the navui CT (`10.10.0.50`) and fetched
from there by navui/headsets (on-demand, MSE or WebRTC), not directly from the
robot. See [docs/CAMERA.md](docs/CAMERA.md) for architecture, endpoints,
go2rtc/nginx config and on-demand behavior.

## Configuration

| Path | Purpose |
|---|---|
| `compose.yaml` | services, launch args, DDS env, mounts |
| `platforms/navbot/ros/src/navbot_docker_bringup/launch/` | per-service launches (`bringup`, `localization`, `navigation`) |
| `platforms/navbot/ros/src/navbot_docker_bringup/config/` | `motor_params.yaml`, `imu_filter_param.yaml`, `ekf.yaml`, `nav2_params.yaml` |
| `platforms/navbot/ros/src/ld06/` | LD06 driver submodule (`ldlidar`, `N-rwal/ld06`, build-time) |
| `core/ros/src/navbot_goal_bridge/`, `platforms/navbot/ros/src/stm32_omni_driver/`, `platforms/navbot/ros/src/imu_ros2_device/` | ROS nodes/drivers |
| `core/agent/navbot_agent/` | HTTP API + PGM previews |
| `core/scripts/navbot-moded.py`, `platforms/navbot/scripts/navbot.service`, `platforms/navbot/scripts/navbot-moded.service`, `platforms/navbot/scripts/navbot-arm.service` | host helper + boot units |
| `docs/` | `API.md`, `CAMERA.md`, `ARM.md`, `OPERATIONS.md`, `TROUBLESHOOTING.md` |

Mode switches are env-driven (set by `navbot-moded`): `NAVBOT_SLAM`,
`NAVBOT_STATIC_MAP`, `NAVBOT_MAP_YAML`, `NAVBOT_USE_EKF`.

See [docs/OPERATIONS.md](docs/OPERATIONS.md) and
[docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md).
