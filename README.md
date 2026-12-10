# navbot_docker

Containerized ROS 2 Jazzy stack for the navbot (Raspberry Pi 5): LD06 lidar +
Yahboom 9-DOF IMU + STM32 omni base, with **lidar-only ICP odometry**, an
**EKF fusing ICP odom + IMU**, and **nav2** planner/controller. Split into
`bringup`, `localization`, and `navigation` services.

The lidar ICP odometry uses the real scan geometry (no wheel encoders). The
optional `robot_localization` EKF fuses it with the IMU yaw/yaw-rate into
`odom→base_link` (`use_ekf:=true`); with `use_ekf:=false` ICP owns
`odom→base_link` directly. The current `compose.yaml` runs **lidar-only**
(`use_ekf:=false`) while the IMU fusion behaviour is being validated.

**nav2 core runs continuously** (`navigation`, `static_map:=false`) and consumes
`/map` + `map→odom` from the `localization` container, which runs the location
backend: **map_server + AMCL** on the selected map (`active_map.yaml` pointer)
in static mode, or **RTAB-Map** in exploration/mapping. Only that light
container swaps, so switching modes/maps never restarts nav2. Static map
switching hot-loads through `map_server` (seconds). `navbot-moded` also starts
**exploration** (RTAB-Map) as the boot fallback when no map exists.

A `goal_pose_bridge` node in the navigation container maps the standard
`/goal_pose` (`geometry_msgs/PoseStamped`) to nav2's `NavigateToPose` action, so
a newer-distro PC can send goals despite the `nav2_msgs` action layout change.

A small `agent` service exposes the same stack over HTTP/JSON
(`navbot-agent`, port 8080): live pose, status, maps, PNG previews, and
goal/cancel actions. It uses one small `rclpy` node (no rosbridge) and has no
access to `docker.sock`.

## Architecture

### Services (`compose.yaml`)

| Service | Runs | Publishes |
|---|---|---|
| `bringup` | LD06 driver, Yahboom IMU driver + Madgwick, STM32 motor driver, static `base_link→laser` and `base_link→imu_link` | `/scan`, `/imu/data_raw`, `/imu/data`, `/imu/mag`, `/tf_static`; subscribes `/cmd_vel` |
| `localization` | `rtabmap_odom/icp_odometry`, optional `robot_localization/ekf_node`; backend: `map_server`+`amcl` (`slam:=false`) or `rtabmap_slam/rtabmap` (`slam:=true`) | `/odom` + `odom→base_link`; static: `/map` + `map→odom` (AMCL); SLAM: `/map` + `map→odom` (RTAB-Map) |
| `navigation` | nav2 `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `goal_pose_bridge` (always on, `static_map:=false`) | costmaps, nav2 actions; `/cmd_vel` (smoothed); subscribes `/goal_pose`, `/map`, `map→odom` |
| `agent` | `navbot_agent` (FastAPI + one rclpy node; `docker/Dockerfile.agent`) | HTTP on `:8080`: status, live pose, maps/previews, goal/cancel; no Docker access |

### TF tree (static mode)

```
map ──(amcl)──► odom ──(icp or ekf)──► base_link ──(static)──► laser
                                                 └───(static)──► imu_link
```

In SLAM mode, `rtabmap` owns `map→odom` instead of AMCL.

### Data flow

```
/scan ──► icp_odometry ─┬─ use_ekf:=false ─► /odom + odom→base_link
                        └─ use_ekf:=true  ─► /odom_icp ─► ekf_node ─► /odom + TF
/imu/data_raw ─► imu_filter_madgwick ─► /imu/data (EKF input when enabled)

data/localization/active_map.yaml ─► map_server ─► /map ─► nav2 global costmap
/scan + /odom ─► amcl ─► map→odom

PC /goal_pose (PoseStamped) ─► goal_pose_bridge ─► nav2 NavigateToPose
nav2 controller/behaviors ─► cmd_vel_nav ─► velocity_smoother ─► /cmd_vel
   ─► stm32_omni_driver ─► serial ─► motors
```

All services use `network_mode: host` + `ipc: host` so ROS 2 DDS works between
containers and a laptop. `bringup` is `privileged` and bind-mounts `/dev` so the
host udev symlinks are visible.

## Requirements

- Docker Engine + Compose v2 (tested on Ubuntu 24.04, aarch64).
- Host udev symlinks (once):
  ```bash
  ./scripts/install_udev.sh
  ```
  Expect `/dev/mylidar` (CP210x `10c4:ea60`), `/dev/myimu` (CH340 `1a86:7523`).
  The STM32 uses `/dev/ttyACM0`.
- Enough free space for the image (~1.4 GB) and a reasonably fast disk
  (see *Troubleshooting* about SD cards).

## Quick start

```bash
docker compose build                  # builds navbot:jazzy once (bringup service)
docker compose --profile nav up -d    # bringup + localization + navigation
docker compose ps
docker compose logs -f localization   # icp_odometry + ekf
docker compose logs -f navigation     # map_server + amcl + nav2
docker compose logs -f bringup        # lidar / imu / motor
```

At boot the stack is started by `navbot.service` (see
[`docs/OPERATIONS.md`](docs/OPERATIONS.md)), so the commands above are mostly
for rebuilding/debugging.

Teleop (Pi or laptop on the same network):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**New map, then navigate:** stop the static `localization` backend (nav2 stays
up), back up the DB/map, start the `mapping` profile, drive with teleop, save
the map, then bring the static backend back:

```bash
docker compose stop localization
cp data/localization/navbot_rtabmap.db data/localization/navbot_rtabmap.db.bak
sudo rm -f data/localization/navbot_rtabmap.db          # fresh map
docker compose --profile mapping up -d mapping
# ... drive, then:
docker exec navbot-mapping bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
docker compose stop mapping
# mark the saved map active + start static nav (AMCL) on it:
curl -s -XPOST -d '{"name":"navbot_map"}' http://127.0.0.1:8091/maps/select
```
Details in [`docs/OPERATIONS.md`](docs/OPERATIONS.md).

**Tuning nav2/config:** `config/` and `launch/` are bind-mounted over the
image, so after editing `nav2_params.yaml` just
`docker compose restart navigation` (no rebuild). Same for `ekf.yaml`
(`restart localization`) and motor/Madgwick (`restart bringup`).

Stop:
```bash
docker compose --profile nav down
```

Navigation without boot (nav-only restart):
```bash
docker compose --profile nav up -d navigation
```

Save the current map as a standard pgm/yaml pair (written into
`data/localization/`, i.e. container `/root/.ros`). In SLAM mode use the
localization container; with nav2 running in static mode you can save its
`/map` from the navigation container instead:
```bash
docker exec navbot-localization bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
```

Switch modes through `navbot-moded` (the agent proxies these). nav2
(`navigation`, `static_map:=false`) is always on; only the `localization`
backend is recreated:
```
static:       localization slam:=false  (map_server + AMCL on active_map.yaml)
exploration:  localization slam:=true   (RTAB-Map owns /map + map->odom)
mapping:      --profile mapping container (RTAB-Map); nav2 keeps running

curl -s -XPOST -d '{"name":"maps/layer1"}' http://127.0.0.1:8091/maps/select
curl -s -XPOST http://127.0.0.1:8091/exploration/start
curl -s -XPOST http://127.0.0.1:8091/exploration/stop
```

## RViz (laptop)

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET   # required over Wi-Fi
rviz2
```
Fixed frame `map`; add Map (`/map`), LaserScan (`/scan`), TF.

TF ownership: `odom→base_link` comes from ICP (or the EKF with
`use_ekf:=true`); `map→odom` comes from AMCL in static mode (or RTAB-Map with
`slam:=true`).

If the laptop uses a Fast DDS initial-peer profile, its `initialPeersList` must
hold the robot's current DHCP address (it can change on power cycle). Reserve
the address or update the XML and restart the `ros2` daemon.

To send a goal from a laptop on a **different ROS distro**, use RViz's
**2D Goal Pose** tool (publishes standard `/goal_pose`, handled by
`goal_pose_bridge`) or `ros2 topic pub /goal_pose ...`. The nav2 RViz panel's
"Nav2 Goal" sends the `nav2_msgs` action directly, which is not wire-compatible
across distro versions.

## HTTP API

The `agent` service is an HTTP/JSON facade (FastAPI + one `rclpy` node). It
publishes a live map pose (composed from `map→odom` and `odom→base_link`), so a
UI can poll `/status` at 2 Hz and draw the robot on a map preview. No
rosbridge, no `docker.sock`, no per-request `ros2` CLI calls.

```bash
docker compose build agent             # after navbot:jazzy exists
docker compose --profile nav up -d agent
docker compose logs -f agent
curl -s http://10.8.0.65:8080/api/v1/status | python3 -m json.tool
```

| Endpoint | Description |
|---|---|
| `GET /api/v1/healthz` | liveness (no auth) |
| `GET /api/v1/status` | mode, nav2 active, localized, live pose, map, topic/TF ages, goal state |
| `GET /api/v1/pose` | map pose (TF-composed, falls back to AMCL), yaw, age |
| `GET /api/v1/maps` | map YAML metadata + `preview_url` |
| `GET /api/v1/maps/{name}/preview.png` | cached PGM→PNG preview |
| `POST /api/v1/goal` | `202` + `{x,y,yaw,frame}`; rejects unless navigation is active, localized, idle and inside the map |
| `POST /api/v1/cancel` (alias `/stop`) | cancel the active goal + brief zero-`cmd_vel` burst |
| `POST /api/v1/initialpose` | `{x,y,yaw}` -> AMCL `/initialpose` (normalized quaternion) |
| `GET /api/v1/map/live.png` | current `/map` as PNG, for live mapping in the UI |
| `POST /api/v1/maps/{name}/load` | select a map: hot-loads via `map_server` when static (seconds); restarts static nav when down/exploration |
| `DELETE /api/v1/maps/{name}` | delete a non-active map's YAML/PGM/DB; `navbot_map` is reserved |
| `GET /api/v1/mapping` | host helper session/container status + `active_map` |
| `POST /api/v1/mapping/start` | `{name, expand}`: new RTAB-Map map or extend an existing DB |
| `POST /api/v1/mapping/stop` | save the map, mark it active, restart navigation on it |
| `POST /api/v1/exploration/start` | RTAB-Map SLAM + nav2 (`static_map:=false`, no AMCL) |
| `POST /api/v1/exploration/stop` | return to static nav on the active map |
| `GET /openapi.json`, `/docs` | OpenAPI schema and docs |

- `mode` is inferred from `/map` publishers + the nav2 lifecycle service
  (`navigation`, `mapping`, `idle`); Docker itself is not queried.
- Pose is composed from `/tf` (`map→odom` + `odom→base_link`) at the TF rate;
  `/amcl_pose` is only a fallback because AMCL republishes it after
  `update_min_d`/`update_min_a`. AMCL resets to `(0,0)` on a navigation restart,
  so re-seed `/initialpose`.
- `localized` means a fresh `map→odom` TF (AMCL in static mode, RTAB-Map in
  SLAM mode). `topics.amcl_age_s` can grow while a stationary robot is still
  localized.
- Goals are rejected while another goal is active; use `/cancel` first. Cancel
  also publishes zero velocity for ~1 s (no `twist_mux` yet). The agent never
  publishes non-zero motion itself.
- `topics.*_age_s` and `tf.*_age_s` surface stale data (the latched pose uses
  its header stamp, not the time the agent received it; `map_age_s` is only set
  for live SLAM/mapping maps).
- Saved-map previews are rendered from PGM with the Python stdlib and cached in
  `/tmp`. During mapping/navigation, `/map/live.png` renders the current
  OccupancyGrid, so the UI can show live mapping without RViz (the UI refreshes
  it about once per second).
- `POST /initialpose` normalizes the yaw quaternion. The UI **Set pose** button
  click-drags a position+heading on the map and publishes it; use it after map
  load or a mapping stop.
- Maps are exported as YAML/PGM under `data/localization` (new maps under
  `data/localization/maps/`). New maps stay in their SLAM frame; they are not
  rotated or translated into the previous map's frame. Nav2 requires a zero map
  origin yaw, so use **Set pose** after loading a new map. The UI draws maps
  exactly as stored and transforms markers/clicks through the origin. Each
  new/expanded map also has an RTAB-Map DB;
  `GET /maps` reports `db` and `expandable` so the UI only offers **Expand**
  where a DB exists.
- Mapping needs the host helper `navbot-moded` (systemd, bound to
  `127.0.0.1:8091`). It allowlists `docker compose` transitions; the agent never
  gets `docker.sock`. Start saves nothing; **Stop & save** runs
  `map_saver_cli`, stops the `mapping` profile, and restarts
  localization/navigation. Re-seed AMCL after the navigation restart.
- The UI side **Maps** drawer lists maps, loads a selected map, creates a new
  map, expands an expandable map, and shows Stop while mapping.

Auth is **off** by default (LAN/WireGuard only). Because `/goal` moves the robot,
set `NAVBOT_API_TOKEN` in `.env` before exposing the API beyond a trusted LAN;
a reverse proxy/UI can add the bearer header server-side. `NAVBOT_API_CORS_ORIGINS`
is only needed for a browser UI that calls the agent directly. `.env` is
gitignored.

## Configuration

| File | Purpose |
|---|---|
| `src/navbot_docker_bringup/launch/bringup.launch.py` | lidar/imu/motor/TF bringup; `lidar_port` arg |
| `src/navbot_docker_bringup/launch/localization.launch.py` | ICP (+ EKF with `use_ekf:=true`); backend `map_server`+AMCL (`slam:=false`, `map_yaml` arg) or RTAB-Map (`slam:=true`, `database_path` arg) |
| `src/navbot_docker_bringup/launch/navigation.launch.py` | nav2 core (controller/planner/behavior/BT/smoother) + goal bridge; runs `static_map:=false`, consuming `/map` + `map→odom` |
| `src/navbot_goal_bridge/` | `/goal_pose` (PoseStamped) -> nav2 `NavigateToPose` (Jazzy side) |
| `src/navbot_docker_bringup/config/motor_params.yaml` | STM32 port/baud, PWM, gains, timeout |
| `src/navbot_docker_bringup/config/imu_filter_param.yaml` | Madgwick (ENU, mag on) |
| `src/navbot_docker_bringup/config/ekf.yaml` | EKF sources/frames (ICP + IMU) |
| `src/navbot_docker_bringup/config/nav2_params.yaml` | AMCL, map_server, costmaps/planner/controller/limits |
| `agent/navbot_agent/` | HTTP API (FastAPI app, rclpy state cache, TF pose, goal/cancel, map previews) |
| `docker/Dockerfile.agent` | agent image (`FROM navbot:jazzy` + FastAPI/uvicorn) |
| `.env.example` | agent token/CORS/port knobs (copy to `.env`, gitignored) |
| `scripts/navbot-moded.py` | localhost allowlisted helper: mapping save, map select/persist, exploration, boot reconcile |
| `scripts/navbot-moded.service` | systemd unit for `navbot-moded` (as `vrtb`) |
| `compose.yaml` | services, launch args, DDS env, device/data mounts |

`config/` and `launch/` are bind-mounted read-only over the installed image
copies, so edits apply with `docker compose restart <service>`; only node
source changes need a rebuild.

Common knobs:
- ICP: `scan_range_min/max`, `Reg/Force3DoF`.
- Odometry source: `use_ekf:=false` (current) = lidar ICP only;
  `use_ekf:=true` = ICP + IMU EKF.
- Mode switches (set by `navbot-moded`, not usually manual): `NAVBOT_SLAM`,
  `NAVBOT_STATIC_MAP`, `NAVBOT_MAP_YAML`, `NAVBOT_USE_EKF` feed the launches.
- EKF: `odom0_config` (ICP) / `imu0_config` (IMU), `imu0_relative`,
  `frequency`; the EKF publishes `/odom` and `odom→base_link`.
- Goal bridge: `goal_topic` (default `/goal_pose`), `action_name`
  (`/navigate_to_pose`), `default_frame` (`map`).
- AMCL: `max/min_particles`, `update_min_d/a`, `initial_pose.*` (starts at
  map origin), `laser_max_range`.
- nav2: `controller_server.FollowPath` (MPPI, holonomic/omni at 5 Hz,
  `model_dt 0.2`, `time_steps 15`, `batch_size 4000`, `vx_min 0.0`,
  `vx_max/vy_max/wz_max = 0.5/0.15/1.2`, TwirlingCritic,
  `PathAngleCritic` weight 5 (forward preference, 0.5 rad threshold),
  `PreferForwardCritic` weight 6), `robot_radius: 0.15` (30 cm diameter),
  `inflation_radius: 0.30`, goal `0.10/0.20`, `velocity_smoother`
  `[0.5, 0.15, 1.2]`. Lateral speed is deliberately limited so longer paths
  rotate to face the path instead of strafing sideways. The center can approach
  ~0.30 m from
  walls (body edge ~0.15 m); 0.8 m gaps are comfortable.
- Motor floor: the body-velocity floor is **off** (`min_linear/min_angular 0`);
  it caused nav2 to lurch/strafe. If the base stalls at low commands, set a
  per-wheel `min_pwm` (e.g. 50-60) in `motor_params.yaml`.
- Practical waypoint accuracy is ~0.10 m: goal tolerance is `0.10/0.20`; the
  open-loop base stops creeping below ~0.1 m/s. Tighter needs motor/driver work.
- Restarting `navigation` resets AMCL to the configured `initial_pose` (0,0).
  Re-seed with RViz **2D Pose Estimate** (`/initialpose`) after a restart.
- RTAB-Map (SLAM mode): `Reg/Strategy=1` (ICP), `RGBD/LinearUpdate`/
  `AngularUpdate`, `Grid/RangeMin`; the launch no longer passes `-d`, so the
  database is reloaded and extended (delete it for a fresh map).

## Operations

See [`docs/OPERATIONS.md`](docs/OPERATIONS.md) for build/update, logs, data
persistence and day-to-day commands.

## Troubleshooting

See [`docs/TROUBLESHOOTING.md`](docs/TROUBLESHOOTING.md). The non-obvious ones:
image build must be single-service; `colcon` must not scan `third_party`; use a
plain install (not `--symlink-install` + `rm build`); DDS over Wi-Fi needs
`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Layout

```
compose.yaml
docker/Dockerfile, entrypoint.sh
docker/Dockerfile.agent       # HTTP agent image
agent/navbot_agent/           # FastAPI app + one rclpy node + PGM previews
src/
  ld06/                      # LD06 driver (ROS package name: ldlidar)
  imu_ros2_device/           # Yahboom serial IMU driver (accel in m/s^2)
  stm32_omni_driver/         # /cmd_vel -> STM32 PWM
  navbot_docker_bringup/     # launches + configs per service
third_party/YbImuLib/        # Yahboom vendor python lib (pip-installed in image)
scripts/udev/                # device symlink rules
scripts/install_udev.sh
scripts/navbot-moded.py      # mapping start/stop/save host helper
scripts/navbot-moded.service
docs/                        # operations + troubleshooting
```

## Roadmap

- **HTTP API Phase 5**: job IDs/SSE, auth/rate-limit hardening, and optional
  live map push (WebSocket/SSE) instead of the 1 Hz PNG refresh.
- **nav2 tuning**: validate MPPI speeds/accels and costmap inflation against
  the real base; tune `velocity_smoother` limits to the STM32 gains.
- **Omni tuning**: lateral speed is limited (`vy_max: 0.15`) with path-facing
  critics enabled; verify on longer real paths and tune the lateral limit if
  tight spaces need more strafing.
- **teleop vs nav2**: both publish `/cmd_vel`; add `twist_mux` to arbitrate.
- **IMU caveat**: the Yahboom gyro dead-bands at rest (reports 0 below a small
  rate) and reports real rates while moving; rely on ICP for slow motion.
- **3D later**: RTAB-Map naturally extends to depth/3D lidar.
- **Storage**: prefer a USB SSD for Docker's data-root; the SD card makes image
  unpack/build slow.
