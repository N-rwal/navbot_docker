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

Navigation currently runs in **static-map mode**: `map_server` loads the saved
`navbot_map.pgm` and **AMCL** provides `map→odom`. The `localization` service
runs ICP only (`slam:=false`). Set `slam:=true` there to run RTAB-Map instead
(it then owns `map→odom`/`/map`; disable `static_map` in the nav launch).

A `goal_pose_bridge` node in the navigation container maps the standard
`/goal_pose` (`geometry_msgs/PoseStamped`) to nav2's `NavigateToPose` action, so
a newer-distro PC can send goals despite the `nav2_msgs` action layout change.

## Architecture

### Services (`compose.yaml`)

| Service | Runs | Publishes |
|---|---|---|
| `bringup` | LD06 driver, Yahboom IMU driver + Madgwick, STM32 motor driver, static `base_link→laser` and `base_link→imu_link` | `/scan`, `/imu/data_raw`, `/imu/data`, `/imu/mag`, `/tf_static`; subscribes `/cmd_vel` |
| `localization` | `rtabmap_odom/icp_odometry`, optional `robot_localization/ekf_node` (+ `rtabmap_slam/rtabmap` when `slam:=true`) | `/odom` + `odom→base_link` (ICP, or EKF when `use_ekf:=true`); with `slam:=true`: `map→odom` + `/map` |
| `navigation` | `map_server`, `amcl`, nav2 `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `velocity_smoother`, `goal_pose_bridge` | `/map` (static), `map→odom` (AMCL), costmaps, nav2 actions; `/cmd_vel` (smoothed); subscribes `/goal_pose` |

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

data/localization/navbot_map.yaml ─► map_server ─► /map ─► nav2 global costmap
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

Switch modes (via the launch args, then restart the affected services):
```
static (current): localization slam:=false  + navigation static_map:=true
SLAM:             localization slam:=true   + navigation static_map:=false
```
`compose.yaml` currently pins `slam:=false` and the nav launch defaults to
`static_map:=true`.

## RViz (laptop)

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET   # required over Wi-Fi
rviz2
```
Fixed frame `map`; add Map (`/map`), LaserScan (`/scan`), TF.

To send a goal from a laptop on a **different ROS distro**, use RViz's
**2D Goal Pose** tool (publishes standard `/goal_pose`, handled by
`goal_pose_bridge`) or `ros2 topic pub /goal_pose ...`. The nav2 RViz panel's
"Nav2 Goal" sends the `nav2_msgs` action directly, which is not wire-compatible
across distro versions.

## Configuration

| File | Purpose |
|---|---|
| `src/navbot_docker_bringup/launch/bringup.launch.py` | lidar/imu/motor/TF bringup; `lidar_port` arg |
| `src/navbot_docker_bringup/launch/localization.launch.py` | ICP (+ EKF with `use_ekf:=true`, + RTAB-Map with `slam:=true`); `database_path` arg |
| `src/navbot_docker_bringup/launch/navigation.launch.py` | map_server + AMCL + nav2 nodes + goal bridge + lifecycle manager; `static_map`, `map_yaml` args |
| `src/navbot_goal_bridge/` | `/goal_pose` (PoseStamped) -> nav2 `NavigateToPose` (Jazzy side) |
| `src/navbot_docker_bringup/config/motor_params.yaml` | STM32 port/baud, PWM, gains, timeout |
| `src/navbot_docker_bringup/config/imu_filter_param.yaml` | Madgwick (ENU, mag on) |
| `src/navbot_docker_bringup/config/ekf.yaml` | EKF sources/frames (ICP + IMU) |
| `src/navbot_docker_bringup/config/nav2_params.yaml` | AMCL, map_server, costmaps/planner/controller/limits |
| `compose.yaml` | services, launch args, DDS env, device/data mounts |

Common knobs:
- ICP: `scan_range_min/max`, `Reg/Force3DoF`.
- Odometry source: `use_ekf:=false` (current) = lidar ICP only;
  `use_ekf:=true` = ICP + IMU EKF.
- EKF: `odom0_config` (ICP) / `imu0_config` (IMU), `imu0_relative`,
  `frequency`; the EKF publishes `/odom` and `odom→base_link`.
- Goal bridge: `goal_topic` (default `/goal_pose`), `action_name`
  (`/navigate_to_pose`), `default_frame` (`map`).
- AMCL: `max/min_particles`, `update_min_d/a`, `initial_pose.*` (starts at
  map origin), `laser_max_range`.
- nav2: `controller_server.FollowPath` (DWB, holonomic/omni at 4 Hz),
  `robot_radius: 0.30`, `inflation_radius: 0.40`, `velocity_smoother` limits.
  The 0.40 inflation leaves the centerline of an 0.8 m gap free.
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
src/
  ld06/                      # LD06 driver (ROS package name: ldlidar)
  imu_ros2_device/           # Yahboom serial IMU driver (accel in m/s^2)
  stm32_omni_driver/         # /cmd_vel -> STM32 PWM
  navbot_docker_bringup/     # launches + configs per service
third_party/YbImuLib/        # Yahboom vendor python lib (pip-installed in image)
scripts/udev/                # device symlink rules
scripts/install_udev.sh
docs/                        # operations + troubleshooting
```

## Roadmap

- **nav2 tuning**: validate DWB speeds/accels and costmap inflation against the
  real base; tune `velocity_smoother` limits to the STM32 gains.
- **Omni tuning**: DWB now runs holonomic (`max_vel_y: 0.15`); verify the
  strafe sign/direction on the real base and tune the lateral limits.
- **teleop vs nav2**: both publish `/cmd_vel`; add `twist_mux` to arbitrate.
- **IMU caveat**: the Yahboom gyro dead-bands at rest (reports 0 below a small
  rate) and reports real rates while moving; rely on ICP for slow motion.
- **3D later**: RTAB-Map naturally extends to depth/3D lidar.
- **Storage**: prefer a USB SSD for Docker's data-root; the SD card makes image
  unpack/build slow.
