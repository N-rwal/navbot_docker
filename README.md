# drone_docker

Containerized ROS 2 Jazzy stack for a small LiDAR/MAVROS drone. Fork of
`navbot_docker`: the wheeled base (STM32 omni drive + Yahboom IMU) is replaced
by a **SpeedyBee F405 Mini (ArduPilot Copter)** over MAVROS, and the companion
is an **Orange Pi Zero 2W**.

The stack runs **LiDAR ICP odometry**, an **EKF fusing ICP + FC IMU**, feeds the
resulting pose to ArduPilot as **external navigation (VisOdom)**, and runs
**Nav2** for planar navigation. Velocity commands go to the FC in `GUIDED`; the
FC holds altitude and does the attitude/rate stabilisation.

> Current deployment snapshot (hosts, services, UI/API wiring, known issues):
> [`docs/SETUP.md`](docs/SETUP.md).

## Architecture

### Services (`compose.yaml`, `name: drone`)

| Service | Runs | Publishes / does |
|---|---|---|
| `bringup` | `ldlidar` (`/scan`), MAVROS `apm.launch` (`fcu_url=/dev/ttyS5:115200`), static `base_link→laser`, `mavros_bridge`, `stream_rates` | `/scan`, `/mavros/*`; `/cmd_vel` → body-velocity setpoint |
| `localization` | `rtabmap_odom/icp_odometry` → `robot_localization/ekf_node`; `vision_bridge`; optional `rtabmap_slam` (`slam:=true`) | `/odom_icp`, `/odom`, `odom→base_link`; `/mavros/vision_pose/pose` (FC external nav); `map→odom` + `/map` in SLAM mode |
| `navigation` (profile `nav`) | `map_server` + `amcl`, nav2 controller/planner/behaviors/BT, `velocity_smoother`, `goal_pose_bridge` | `/map` (static), `map→odom` (AMCL), nav2 actions, smoothed `/cmd_vel` |
| `agent` (profile `nav`) | FastAPI + one rclpy node (`navbot_agent`) | HTTP/JSON on `:8080` (status, pose, maps, goals) |
| `mapping` (profile `mapping`) | RTAB-Map SLAM + ICP (`slam:=true`) | `map→odom` + `/map` for mapping sessions |

Container names still use the `navbot-` prefix (`navbot-bringup`, etc.).

### TF and data flow

```
map --(AMCL | RTAB-Map)--> odom --(EKF)--> base_link --> laser
```

- `icp_odometry` publishes `/odom_icp`; the EKF fuses it with
  `/mavros/imu/data` and owns `/odom` + `odom→base_link` (`use_ekf:=true`).
- `vision_bridge` republishes the **local** `/odom` (not the AMCL/RTAB-Map map
  pose) as `/mavros/vision_pose/pose`, frame `map`, `z=0`, with a one-time yaw
  offset from the FC IMU. MAVROS sends it as `VISION_POSITION_ESTIMATE`;
  ArduPilot's `AP_VisualOdom`/EKF3 use it as external nav.
- Nav2 plans on `map`; `map→odom` comes from AMCL (static map) or RTAB-Map.

### `/cmd_vel` semantics (drone, not wheeled base)

`mavros_bridge` turns the planar `geometry_msgs/Twist` into a MAVROS
`PositionTarget` on `/mavros/setpoint_raw/local` with
`coordinate_frame=FRAME_BODY_OFFSET_NED` and a mask that ignores position,
acceleration and absolute yaw:

| Twist | Sent |
|---|---|
| `linear.x` | body forward velocity (m/s) |
| `linear.y` | body left velocity (m/s, sent as `-y`) |
| `linear.z` | ignored (`velocity.z = 0`) — FC holds altitude |
| `angular.z` | yaw rate (rad/s, sent as `-`) |

Runs at 20 Hz with a 0.5 s watchdog; only active when **armed** and in
**GUIDED**. `GUIDED` requires a position estimate (`ModeGuided::requires_position`),
which is exactly what VisOdom provides indoors (no GPS).

## Hardware

- Companion: **Orange Pi Zero 2W**, Ubuntu 24.04 aarch64, user `orangepi`
  (password `orangepi`), `10.8.0.66`.
- FC: **SpeedyBee F405 Mini**, ArduPilot Copter 4.7.3. USB to the dev PC is
  `/dev/ardupilot`; the drone link is **FC UART3 ↔ OPI UART5 `/dev/ttyS5`**
  (115200, `SERIAL3_PROTOCOL=2`).
- LiDAR: **LD06/LD19** at **230400** (hardcoded in the driver). Currently a
  CP210x USB adapter → `/dev/mylidar`. A direct OPI UART is possible: UART2 on
  **PH5/PH6** (free), enabled with `overlays=ph-uart5 ph-uart2` in
  `/boot/orangepiEnv.txt` → `/dev/ttyS2`.
- Battery: 4S.

## Requirements

- Docker Engine + Compose v2.
- FC serial access: user in `dialout` (the containers are privileged).
- udev symlink (once): `./scripts/install_udev.sh` → `/dev/mylidar`.
- Props off for every bench/arming/motor test.

## Getting the code

The LD06 driver is a submodule (`src/ld06` → `N-rwal/ld06`, public HTTPS):

```bash
git clone --recurse-submodules git@github.com:N-rwal/navbot_docker.git
# existing checkout:
git submodule update --init --recursive
```

`src/ld06` is **compiled into the image**; bumping the pointer needs
`docker compose build`.

## Quick start

```bash
docker compose build                  # drone:jazzy (bringup is the build service)
docker compose up -d bringup localization
docker compose ps
docker compose logs -f bringup        # ldlidar + mavros + bridges
docker compose logs -f localization   # icp_odometry + ekf + vision_bridge
```

`bringup`/`localization` config and launch files are bind-mounted over the
installed copies, so edits apply with `docker compose restart <service>`; only
node source / the `ld06` submodule need a rebuild.

## Mapping and navigation

Static-map mode (default) needs a saved map in `data/localization/`
(container `/root/.ros`). To build one:

```bash
docker compose stop localization navigation
docker compose --profile mapping up -d mapping
# move the drone (props off / hand-carry) to cover the room, then:
docker exec navbot-mapping bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
docker compose stop mapping
docker compose --profile nav up -d localization navigation
```

Then nav2 runs `map_server` (`/root/.ros/navbot_map.yaml`) + AMCL
(`map→odom`). Verify `/map`, `map→odom`, lifecycle ACTIVE, and costmaps on
`/scan`. Use `static_map:=false` with localization `slam:=true` to run Nav2
directly on RTAB-Map (`map→odom`, `/map`) instead.

Goal: publish `/goal_pose` (RViz **2D Goal Pose**) — `goal_pose_bridge` calls
the local `navigate_to_pose` action. Laptop RViz: `ROS_DOMAIN_ID=0`,
`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, fixed frame `map`.

## FC external nav and safety

- `VISO_TYPE=1`, `EK3_SRC1_POSXY=6` (ExternalNav), `EK3_SRC1_YAW=6`,
  `EK3_SRC1_POSZ=1` (baro). FC EKF3 consumes `VISION_POSITION_ESTIMATE`; check
  with `/mavros/local_position/pose` tracking `/odom`.
- Pre-arm `VisOdom: not healthy` means no fresh vision estimate (<300 ms) —
  inspect `vision_bridge`, MAVROS `vision_pose` plugin, and QoS/frame_id.
- Bench-only: `ARMING_SKIPCHK=-1` (VISION arm-check is bit 18; `65535` does not
  cover it). Reset before flight.
- Before flight: reset `ARMING_SKIPCHK`, `FS_THR_ENABLE=2` (Land), restore all
  failsafes. **Props off** for arming/motor tests; a FC reboot can twitch motors.
- RC (currently unused): S.BUS on the `R2/SBUS` pad; PPM is not supported by
  this FC; `chancount=0` until the receiver/TX path is sorted.
- Altitude: baro for now; the DTS6012M (SERIAL6) / VL53L1X (I2C) rangefinders
  are not yet publishing. Set `EK3_SRC1_POSZ=2` once one is healthy.

## Configuration

| File | Purpose |
|---|---|
| `src/navbot_docker_bringup/launch/bringup.launch.py` | lidar + MAVROS + `mavros_bridge` + `stream_rates` |
| `src/navbot_docker_bringup/launch/localization.launch.py` | ICP, EKF (`use_ekf`), `vision_bridge`, RTAB-Map (`slam`) |
| `src/navbot_docker_bringup/launch/navigation.launch.py` | map_server/AMCL/nav2/`goal_pose_bridge`; `static_map`, `map_yaml` |
| `src/navbot_docker_bringup/config/ekf.yaml` | EKF sources (`/odom_icp` + `/mavros/imu/data`) |
| `src/navbot_docker_bringup/config/nav2_params.yaml` | AMCL, map_server, costmaps/planner/controller |
| `src/drone_bridge/drone_bridge/` | `mavros_bridge`, `vision_bridge`, `stream_rates` |
| `src/ld06/` | LD06 driver submodule (`ldlidar`, build-time) |
| `src/navbot_goal_bridge/` | `/goal_pose` → `navigate_to_pose` |
| `scripts/udev/lidar.rules` | `/dev/mylidar` (authoritative) |
| `compose.yaml` | services, launch args, DDS env, mounts |

## Layout

```
compose.yaml
docker/Dockerfile, Dockerfile.agent, entrypoint.sh
agent/navbot_agent/            # HTTP agent (inherited, FastAPI + rclpy)
src/drone_bridge/              # MAVROS bridge, vision bridge, stream rates
src/ld06/                      # LD06 driver submodule (N-rwal/ld06)
src/navbot_docker_bringup/     # launches + configs
src/navbot_goal_bridge/
scripts/                       # udev, navbot-moded helper, systemd units
docs/
```

## Open items

- **Stability under load**: OPI 2W (1.4 GiB) is tight running ICP + nav2;
  `planner_server` can miss heartbeats and nav2 drops. Tune ICP rate / MPPI
  batch / costmap rates before long runs.
- Verify VisOdom prearm without `ARMING_SKIPCHK` (props off).
- Altitude: bring up a rangefinder and switch `EK3_SRC1_POSZ=2`.
- RC: not decoded yet (S.BUS/PPM); unused for MAVLink GUIDED.
- Timesync/baud tuning (921600 was unreliable; 115200/230400 preferred).
- Optional: LiDAR on OPI UART2 (abandoned for now — signal-integrity issue).
