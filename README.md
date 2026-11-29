# navbot_docker

Containerized ROS 2 Jazzy stack for the navbot (Raspberry Pi 5): LD06 lidar +
Yahboom 9-DOF IMU + STM32 omni base, with **lidar-only ICP odometry** and
**RTAB-Map 2D SLAM**. Split into `bringup` and `localization` services;
`navigation` (nav2) is scaffolded for later.

This mirrors a validated native setup, but reproducible and service-isolated.
It deliberately drops the old RF2O + `robot_localization` EKF pipeline, which
drifted and mis-oriented translations; RTAB-Map + ICP uses the real scan
geometry and needs no wheel encoders.

## Architecture

### Services (`compose.yaml`)

| Service | Runs | Publishes |
|---|---|---|
| `bringup` | LD06 driver, Yahboom IMU driver + Madgwick, STM32 motor driver, static `base_link→laser` | `/scan`, `/imu/data_raw`, `/imu/data`, `/imu/mag`, `/tf_static`; subscribes `/cmd_vel` |
| `localization` | `rtabmap_odom/icp_odometry`, `rtabmap_slam/rtabmap` | `/odom` + `odom→base_link` (ICP); `map→odom` + `/map` (SLAM) |
| `navigation` | nav2 (placeholder, `nav` profile) | — |

### TF tree

```
map ──(rtabmap)──► odom ──(icp_odometry)──► base_link ──(static)──► laser
```

### Data flow

```
/scan ──► icp_odometry ──► /odom + odom→base_link
   │                              │
   └──────────► rtabmap ──────────┴──► map→odom + /map
/cmd_vel ──► stm32_omni_driver ──► serial ──► motors
/imu/data_raw ──► imu_filter_madgwick ──► /imu/data   (available for nav2/EKF)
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
docker compose build            # builds navbot:jazzy once (bringup service)
docker compose up -d bringup localization
docker compose ps
docker compose logs -f localization   # icp_odometry + rtabmap
docker compose logs -f bringup        # lidar / imu / motor
```

Teleop (Pi or laptop on the same network):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Stop:
```bash
docker compose down
```

Navigation (later, `nav` profile):
```bash
docker compose --profile nav up -d navigation
```

## RViz (laptop)

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET   # required over Wi-Fi
rviz2
```
Fixed frame `map`; add Map (`/map`), LaserScan (`/scan`), TF.

## Configuration

| File | Purpose |
|---|---|
| `src/navbot_docker_bringup/launch/bringup.launch.py` | lidar/imu/motor/TF bringup; `lidar_port` arg |
| `src/navbot_docker_bringup/launch/localization.launch.py` | ICP + RTAB-Map params, `database_path` arg |
| `src/navbot_docker_bringup/config/motor_params.yaml` | STM32 port/baud, PWM, gains, timeout |
| `src/navbot_docker_bringup/config/imu_filter_param.yaml` | Madgwick (ENU, mag on) |
| `compose.yaml` | services, DDS env, device mapping, data mount |

Common knobs:
- ICP: `scan_range_min/max`, `Reg/Force3DoF`.
- RTAB-Map: `Reg/Strategy=1` (ICP), `RGBD/LinearUpdate`/`AngularUpdate`
  (node spacing), `Grid/RangeMin` (ignore self-returns).
- Fresh map each run: `arguments=['-d']` in `localization.launch.py`.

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

- **nav2 + EKF**: add `robot_localization` fusing ICP odom + IMU yaw/vyaw, then
  nav2 planner/controller/costmaps behind the `navigation` service. The IMU is
  already publishing correct `m/s^2` / `rad/s`.
- **IMU caveat**: the Yahboom gyro dead-bands at rest (reports 0 below a small
  rate) and reports real rates while moving; rely on ICP for slow motion.
- **3D later**: RTAB-Map naturally extends to depth/3D lidar.
- **Storage**: prefer a USB SSD for Docker's data-root; the SD card makes image
  unpack/build slow.
