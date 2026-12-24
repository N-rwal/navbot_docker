# drone_docker

Drone platform stack (`platforms/drone/`) in the shared `navbot_docker` repo:
containerized ROS 2 Jazzy stack for a small LiDAR/ArduPilot DDS drone. The
wheeled base is replaced by a **Matek H743-SLIM V3
(ArduPilot Copter 4.7.3, AP_DDS)** over a **micro-ROS serial link**, and the
flight computer is a **Raspberry Pi 5**.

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
| `micro-ros` | `drone-micro-ros:jazzy` (micro-ROS agent + `ardupilot_msgs`) | FC DDS link on `/dev/ttyAMA0` @ **1.5 Mbaud** (`SERIAL5`, Pi 5 UART0 GPIO14/15) |
| `bringup` | `sllidar_s3` (`/scan`), static `base_link→laser`, `dds_bridge` | `/scan`; `/cmd_vel` → `/ap/cmd_vel` (armed + GUIDED) |
| `localization` | `rtabmap_odom/icp_odometry` → `robot_localization/ekf_node`; `imu_bridge`; `vision_bridge`; optional `rtabmap_slam` (`slam:=true`) | `/odom_icp`, `/odom`, `odom→base_link`; `/imu/data`; `/ap/tf` (FC external nav); `map→odom` + `/map` in SLAM mode |
| `navigation` (profile `nav`) | `map_server` + `amcl`, nav2 controller/planner/behaviors/BT, `velocity_smoother`, `goal_pose_bridge` | `/map` (static), `map→odom` (AMCL), nav2 actions, smoothed `/cmd_vel` |
| `agent` (profile `nav`) | FastAPI + one rclpy node (`navbot_agent`) | HTTP/JSON on `:8080` (status, pose, maps, goals) |
| `mapping` (profile `mapping`) | RTAB-Map SLAM + ICP (`slam:=true`) | `map→odom` + `/map` for mapping sessions |

Container names still use the `navbot-` prefix (`navbot-bringup`, etc.).

### TF and data flow

```
map --(AMCL | RTAB-Map)--> odom --(EKF)--> base_link --> laser
```

- `icp_odometry` publishes `/odom_icp`; the EKF fuses it with `/imu/data`
  (from `imu_bridge`, which converts the AP FRD IMU to ROS FLU and uses
  yaw-rate) and owns `/odom` + `odom→base_link` (`use_ekf:=true`).
- `vision_bridge` republishes the **local** `/odom` (not the AMCL/RTAB-Map map
  pose) as `/ap/tf` (`tf2_msgs/TFMessage`, `odom→base_link`, `z=0`) with a
  one-time yaw offset from `/ap/pose/filtered`. ArduPilot's
  `AP_ExternalOdom`/EKF3 consume it as external nav.
- Nav2 plans on `map`; `map→odom` comes from AMCL (static map) or RTAB-Map.

### `/cmd_vel` semantics (drone, not wheeled base)

`dds_bridge` turns the planar `geometry_msgs/Twist` into a
`geometry_msgs/TwistStamped` on `/ap/cmd_vel` with `frame_id=base_link`:

| Twist | Sent |
|---|---|
| `linear.x` | body forward velocity (m/s) |
| `linear.y` | body left velocity (m/s, ROS FLU) |
| `linear.z` | ignored (`0`) — FC holds altitude |
| `angular.z` | yaw rate (rad/s, ROS CCW positive) |

Runs at 20 Hz with a 0.5 s watchdog; only active when **armed** and in
**GUIDED** (Copter mode 4). `GUIDED` requires a position estimate, which is
what external nav (`/ap/tf`) provides indoors (no GPS).

## Hardware

- Flight computer: **Raspberry Pi 5**, Ubuntu 24.04 (aarch64),
  `vrtb@10.10.0.88` (password `vrtb`), repo `/home/vrtb/navbot_docker`.
- FC: **Matek H743-SLIM V3**, ArduPilot Copter 4.7.3 with AP_DDS. Dev USB is
  `/dev/ttyACM0` on the dev PC; the DDS link is **FC SERIAL5 (UART8,
  `R8`/`T8`) ↔ RPi 5 UART0 `/dev/ttyAMA0` (GPIO14/15)** at **1.5 Mbaud**
  (`SERIAL5_PROTOCOL=45`, `SERIAL5_BAUD=1500`). The Pi serial console must be
  disabled (no `console=serial0`, no `serial-getty@ttyAMA0`).
- GPS/compass (optional): BZ-251 on SERIAL1 (115200, u-blox) and I2C2
  (`PB10/PB11`, QMC5883).
- LiDAR: **RPLIDAR S3** at **1 Mbaud**, CP210x/CH340 USB adapter → `/dev/mylidar`;
  direct UART is not used. The old LD06 driver is disabled in the drone image.
- Battery: 4S.

## Requirements

- Docker Engine + Compose v2.
- FC serial access: user in `dialout` (the containers are privileged).
- udev symlink (once): `./platforms/drone/scripts/install_udev.sh` → `/dev/mylidar`.
- Props off for every bench/arming/motor test.

## Getting the code

The LiDAR driver is a submodule (`platforms/drone/ros/src/sllidar_ros2` →
`N-rwal/sllidar_ros2`, public HTTPS, RPLIDAR S3):

```bash
git clone --recurse-submodules git@github.com:N-rwal/navbot_docker.git
# existing checkout:
git submodule update --init --recursive
```

`platforms/drone/ros/src/sllidar_ros2` is **compiled into the image**; bumping the
pointer needs `./nb build`. The old `ld06` submodule is kept in-tree but removed
from the drone build.

## Quick start

```bash
./nb build                  # drone:jazzy + drone-micro-ros:jazzy
./nb up -d micro-ros bringup localization
./nb ps
./nb logs -f micro-ros      # FC DDS serial link
./nb logs -f bringup        # sllidar_s3 + dds_bridge
./nb logs -f localization   # icp + imu_bridge + ekf + vision_bridge
```

`bringup`/`localization` config and launch files are bind-mounted over the
installed copies, so edits apply with `./nb restart <service>`; only
node source / the `sllidar_ros2` submodule need a rebuild.

## Mapping and navigation

Static-map mode (default) needs a saved map in `data/localization/`
(container `/root/.ros`). To build one:

```bash
./nb stop localization navigation
./nb --profile mapping up -d mapping
# move the drone (props off / hand-carry) to cover the room, then:
docker exec navbot-mapping bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
./nb stop mapping
./nb --profile nav up -d localization navigation
```

Then nav2 runs `map_server` (`/root/.ros/navbot_map.yaml`) + AMCL
(`map→odom`). Verify `/map`, `map→odom`, lifecycle ACTIVE, and costmaps on
`/scan`. Use `static_map:=false` with localization `slam:=true` to run Nav2
directly on RTAB-Map (`map→odom`, `/map`) instead.

Goal: publish `/goal_pose` (RViz **2D Goal Pose**) — `goal_pose_bridge` calls
the local `navigate_to_pose` action. DDS is localhost-only
(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`,
`ROS_DOMAIN_ID=0`): use the HTTP API/UI externally, or run RViz/CLI inside a
container on the robot (fixed frame `map`).

## FC external nav and safety

- `VISO_TYPE=1`, `EK3_SRC1_POSXY=6` (ExternalNav), `EK3_SRC1_YAW=6`,
  `EK3_SRC1_POSZ=1` (baro). FC EKF3 consumes `/ap/tf`; check
  `/ap/pose/filtered` and `/ap/tf`.
- Pre-arm `VisOdom: not healthy` means no fresh `/ap/tf` (<300 ms) — inspect
  `vision_bridge`, `/ap/tf`, QoS/frame_id.
- `ARMING_SKIPCHK` is a bitmask of checks to **skip** (not `-1`): all-checks =
  `2097150`; VISION = bit 18 (`262144`). Reset before flight.
- `RC5_OPTION=165` is the motor e-stop. With no RC it latches low and blocks
  ROS arming; set `RC5_OPTION=0` for bench tests or hold channel 5 high.
- Before flight: reset `ARMING_SKIPCHK`/`RC5_OPTION`, set `FS_THR_ENABLE=2`
  (Land), restore all failsafes. **Props off** for arming/motor tests; a FC
  reboot can twitch motors.
- RC: not connected; SERIAL7 is RCin on the Matek board; `chancount=0`.
- Altitude: baro for now; rangefinders are not yet publishing. Set
  `EK3_SRC1_POSZ=2` once one is healthy.

## Configuration

| File | Purpose |
|---|---|
| `platforms/drone/ros/src/navbot_docker_bringup/launch/bringup.launch.py` | lidar + `dds_bridge` |
| `platforms/drone/ros/src/navbot_docker_bringup/launch/localization.launch.py` | ICP, EKF (`use_ekf`), `imu_bridge`, `vision_bridge`, RTAB-Map (`slam`) |
| `platforms/drone/ros/src/navbot_docker_bringup/launch/navigation.launch.py` | map_server/AMCL/nav2/`goal_pose_bridge`; `static_map`, `map_yaml` |
| `platforms/drone/ros/src/navbot_docker_bringup/config/ekf.yaml` | EKF sources (`/odom_icp` + `/imu/data`) |
| `platforms/drone/ros/src/navbot_docker_bringup/config/nav2_params.yaml` | AMCL, map_server, costmaps/planner/controller |
| `platforms/drone/ros/src/drone_bridge/drone_bridge/` | `dds_bridge`, `imu_bridge`, `vision_bridge` |
| `platforms/drone/ros/src/sllidar_ros2/` | RPLIDAR S3 driver submodule (`sllidar_ros2`, build-time) |
| `core/ros/src/navbot_goal_bridge/` | `/goal_pose` → `navigate_to_pose` |
| `platforms/drone/scripts/udev/lidar.rules` | `/dev/mylidar` (authoritative) |
| `platforms/drone/docker/Dockerfile.micro-ros`, `platforms/drone/docker/micro-ros-entrypoint.sh` | micro-ROS agent image (Jazzy + `ardupilot_msgs`) |
| `compose.yaml` + `platforms/drone/compose.override.yaml` | services, launch args, DDS env, mounts |

## Layout

```
compose.yaml
platforms/drone/compose.override.yaml
platforms/drone/docker/Dockerfile, Dockerfile.micro-ros, micro-ros-entrypoint.sh
core/docker/Dockerfile.agent, entrypoint.sh
core/agent/navbot_agent/       # shared HTTP agent (FastAPI + rclpy)
platforms/drone/ros/src/drone_bridge/              # dds_bridge, imu_bridge, vision_bridge
platforms/drone/ros/src/sllidar_ros2/              # RPLIDAR S3 driver submodule (N-rwal/sllidar_ros2)
platforms/drone/ros/src/navbot_docker_bringup/     # launches + configs
core/ros/src/navbot_goal_bridge/
platforms/drone/scripts/       # udev + systemd units (moded helper is core/scripts/)
platforms/drone/docs/
```

## Open items

- **Stability under load**: re-check on the Pi 5 (the old OPI 2W 1.4 GiB note is
  legacy); tune ICP rate / nav2 rates before long runs.
- Verify VisOdom prearm with the VISION check enabled (props off).
- Altitude: bring up a rangefinder and switch `EK3_SRC1_POSZ=2`.
- RC: not connected (SERIAL7 RCin); unused for DDS GUIDED.
- FC link is `/dev/ttyAMA0` (Pi 5 UART0, GPIO14/15) @ 1.5 Mbaud; FC SERIAL5
  (UART8) uses `SERIAL5_PROTOCOL=45`, `SERIAL5_BAUD=1500`. The Pi serial
  console must be off or it fights the DDS port.
- Direct-LiDAR UART is not used; the CP210x USB adapter is the working path.
