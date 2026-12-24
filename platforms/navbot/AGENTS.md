# AGENTS.md

Operational notes for agent sessions working on this repo (navbot Docker stack;
public repo — keep secrets out).

## Host / repo

- Host: aarch64 Linux SBC with Docker Engine + Compose v2. Service units default
  to user `vrtb`; adjust `User`/paths for another robot user.
- Repo on the robot: `~/navbot_docker`, branch `main` (platform `navbot` in
  the shared core repo), upstream `git@github.com:N-rwal/navbot_docker.git`.
- One-time per checkout: `echo navbot > .platform` (or export
  `NAVBOT_PLATFORM=navbot`) so `./nb` selects this platform. Shared code is in
  `core/`; navbot assets in `platforms/navbot/`.
- **LiDAR driver is a submodule**: `platforms/navbot/ros/src/ld06` →
  `N-rwal/ld06` (public HTTPS). Clone with `--recurse-submodules` or
  `git submodule update --init platforms/navbot/ros/src/ld06`. It is compiled
  into the image; bumping the pointer needs `./nb build`.

## Stack shape

- Images: `navbot:jazzy` (ROS 2 Jazzy + RTAB-Map + nav2 + robot_localization),
  `navbot-agent:jazzy` (agent; `FROM navbot:jazzy` + FastAPI/uvicorn).
- Services (base `compose.yaml` + `platforms/navbot/compose.override.yaml`):
  `bringup`, `localization`, `navigation` (profile `nav`; started at boot by
  `navbot.service`), `agent` (profile `nav`, `:8080`), `mapping` (profile
  `mapping`, RTAB-Map session, no restart), `arm` (profile `arm`, optional
  OpenManipulator-X control, manual start).
- `platforms/navbot/ros/src/navbot_docker_bringup/{config,launch}` are bind-mounted read-only over the
  installed copies → edits apply with `./nb restart <service>`; node
  source changes need a rebuild.
- `bringup`: LD06 (`/scan`), Yahboom IMU + Madgwick (`/imu/data`), STM32 motor
  (`/cmd_vel`), static `base_link→laser` / `base_link→imu_link`.
- `localization`: location backend + `rtabmap_odom/icp_odometry`.
  `use_ekf:=false` → ICP owns `/odom` + `odom→base_link`; `use_ekf:=true` → EKF
  owns them. Backend: `slam:=false` → `map_server` + `amcl` (loads
  `active_map.yaml`); `slam:=true` → RTAB-Map (`/map`, `map→odom`).
- `navigation`: nav2 core only, always on (`static_map:=false`): MPPI controller,
  NavFn planner, behaviors, BT navigator, velocity smoother, `goal_pose_bridge`.
  Consumes `/map` + `map→odom` from `localization`; mode/map switches never
  restart nav2.
- `agent`: FastAPI + one rclpy node; pose from `/tf`; no `docker.sock`; modes
  inferred from ROS + the helper's mapping session marker. Runs missions as
  sequenced `NavigateToPose` goals (pause/resume/cancel) while idle. Also
  publishes `/cmd_vel` teleop (`POST /api/v1/teleop`, TTL watchdog, rejected
  during goals/missions) and controls the arm when present
  (`GET /api/v1/arm`, `POST /api/v1/arm/joints` via the JTC topic,
  `POST /api/v1/arm/gripper` via the GripperCommand action, and
  `POST /api/v1/arm/torque` via the hardware SetBool service; torque change
  gates joint/gripper commands).
- Full HTTP API reference: `docs/API.md` (status, teleop, arm, maps, missions,
  auth, schemas, examples). Camera streaming (go2rtc on navui CT, MSE/WebRTC
  endpoints, on-demand/no-idle-flux) is in `docs/CAMERA.md`.
- Auth: disabled when `NAVBOT_API_TOKEN` and `NAVBOT_API_USER/PASSWORD` are all
  empty; bearer and/or HTTP Basic otherwise (either accepted if both set).
  `/api/v1/healthz` stays open. The navui nginx proxy injects Basic credentials
  server-side.
- `navbot-moded`: host systemd helper (`127.0.0.1:8091`, docker group) owning
  mapping start/stop/save, map select/persist, mission save/delete, exploration,
  boot reconcile. Active map: `data/localization/active_map` (name) +
  `active_map.yaml` (pointer). Session marker:
  `data/localization/.navbot-session.json`.
- Missions: `data/localization/missions/<name>.json` (`name`, bound `map`,
  ordered `{x,y,yaw}` waypoints); agent reads `/data` ro, writes go through
  `navbot-moded`. Executing requires the mission's map to be the active,
  localized map and no active goal/mission. Active missions can be paused,
  resumed, canceled, and toggled to loop from the last waypoint.
- `network_mode: host`, `ipc: host`, DDS `ROS_DOMAIN_ID=0`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`.
  DDS is localhost-only per robot so LAN robots cannot mix topics; external
  access is via the HTTP API (port 8080).

## Commands

```bash
cd ~/navbot_docker
./nb --profile nav up -d
./nb ps
./nb logs -f --tail=50 localization
./nb logs -f --tail=50 navigation
./nb restart localization      # reload backend/EKF or reset odom
./nb restart bringup           # lidar / imu / motors
./nb build                     # single image (bringup)
./nb build agent               # after navbot:jazzy exists
./nb --profile nav up -d agent
sudo systemctl status navbot-moded --no-pager
curl -s http://127.0.0.1:8091/healthz
sudo systemctl restart navbot
./nb --profile nav down

# teleop / arm (authenticate with -u user:pass or Authorization: Bearer <token>)
curl -s -u navbot:PASS -H 'Content-Type: application/json' \
  -d '{"vx":0.1,"vy":0,"wz":0,"ttl_ms":500}' http://127.0.0.1:8080/api/v1/teleop
curl -s -u navbot:PASS -XPOST http://127.0.0.1:8080/api/v1/teleop/stop
curl -s -u navbot:PASS http://127.0.0.1:8080/api/v1/arm
curl -s -u navbot:PASS -H 'Content-Type: application/json' \
  -d '{"positions":[0.0,0.0,0.0,0.0]}' http://127.0.0.1:8080/api/v1/arm/joints

# modes via the helper (the agent proxies these on /api/v1)
curl -s -XPOST -d '{"name":"maps/layer1"}' http://127.0.0.1:8091/maps/select
curl -s -XPOST http://127.0.0.1:8091/exploration/start
curl -s -XPOST http://127.0.0.1:8091/exploration/stop

# missions (saved/executed through the agent)
curl -s http://127.0.0.1:8080/api/v1/missions
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/<name>/execute
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/<name>/pause
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/<name>/cancel
```

## Devices

`/dev/mylidar` (LD06, CP210x), `/dev/myimu` (IMU, CH340), `/dev/ttyACM0` (STM32),
`/dev/openmanipulator` (FT232H `0403:6014`, latency_timer=1); installed by
`platforms/navbot/scripts/install_udev.sh`.

## Robot arm (`navbot-arm`)

- Image `navbot-arm:jazzy` built from `platforms/navbot/docker/Dockerfile.arm` (separate from
  `navbot:jazzy`; clones pinned ROBOTIS jazzy packages at build time and copies
  the local xacros in `platforms/navbot/arm/`). Profile `arm`, manual start, `restart: "no"`.
- `./nb build arm && ./nb --profile arm up -d arm`.
  Install `platforms/navbot/scripts/navbot-arm.service` (adjust user/paths) and enable it for
  conditional boot start when `/dev/openmanipulator` exists.
  Stop with `./nb --profile arm stop arm` (service uses
  `stop_signal: SIGINT` so Torque OFF is written).
- Default active xacro enables torque and holds pose; passive mode via
  `NAVBOT_ARM_CONTROL_TYPE=open_manipulator_x_position_local_passive`.
- Calibration offsets (ID10 yaw, ID12 joint3, XL430 gripper) and details:
  `docs/ARM.md`.

## Key gotchas

- Build only on `bringup` (one image tag); `colcon` must be a plain
  `--base-paths src` build (not `--symlink-install`).
- Don't interrupt the first image unpack; a corrupt image needs
  `docker rmi -f navbot:jazzy` + rebuild.
- nav2 core is always on; only `localization` (or `mapping`) is recreated on
  mode/map changes. Never run two `/map`/`map→odom` or odometry TF owners.
- Static map switch hot-loads via `map_server/load_map`; from exploration/down
  it recreates `localization`. AMCL starts at `(0,0,0)` on a localization
  restart — re-seed with **Set pose**.
- Mapping keeps nav2 running; `mode=mapping` comes from the session marker (goals
  rejected). `Stop & save` marks the saved map active and restores the static
  backend.
- Fresh boot: active map → static backend; no map → exploration.
- `goal_pose_bridge` maps `/goal_pose` → `NavigateToPose`; from a non-Jazzy PC
  use RViz "2D Goal Pose", not the nav2 panel.
- No `twist_mux`: nav2 and teleop both publish `/cmd_vel`; supervise motion.
- `navbot.service` waits for NTP + serial devices at boot; restart it after a
  rebuild or if TF timestamps look stale after boot.
- If serial devices were missing at container start, bringup drivers fail to
  open and ICP can sit in a failed/drifted state: plug devices, then
  `./nb restart bringup` and `./nb restart localization`.
