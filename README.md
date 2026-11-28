# navbot_docker

Containerized ROS 2 Jazzy stack for the navbot (Raspberry Pi 5): LD06 lidar +
Yahboom 9-DOF IMU + STM32 omni base, with lidar-only ICP odometry and
RTAB-Map 2D SLAM. Split into `bringup` and `localization` services; `navigation`
(nav2) is scaffolded for later.

This mirrors the validated native setup, but reproducible and service-isolated.

## Services (`compose.yaml`)

| Service | Role |
|---|---|
| `bringup` | LD06 driver → `/scan`, Yahboom IMU + Madgwick → `/imu/data`, STM32 motor driver, static `base_link→laser` |
| `localization` | `rtabmap_odom/icp_odometry` → `odom→base_link` + `/odom`; `rtabmap_slam/rtabmap` → `map→odom` + `/map` |
| `navigation` | nav2 (placeholder, `nav` profile) |

All services use `network_mode: host` so ROS 2 DDS discovery works between the
containers and your laptop's RViz (same `ROS_DOMAIN_ID`).

## Requirements

- Docker + Compose v2 (host: Ubuntu 24.04, aarch64).
- Stable device symlinks on the host (once):
  ```bash
  ./scripts/install_udev.sh
  ```
  Expect `/dev/mylidar` (CP210x, `10c4:ea60`) and `/dev/myimu` (CH340,
  `1a86:7523`). STM32 is `/dev/ttyACM0`.

## Build & run

```bash
docker compose build
docker compose up -d bringup localization
docker compose logs -f localization      # icp_odometry + rtabmap
docker compose logs -f bringup           # lidar/imu/motor
docker compose ps
```

Teleop (from the Pi or laptop on the same network):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Stop:
```bash
docker compose down
```

Navigation (later):
```bash
docker compose --profile nav up -d navigation
```

## RViz (laptop)

Set the same discovery settings as the containers before launching RViz:
```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET   # needed over Wi-Fi
```
Fixed frame `map`, add Map (`/map`), LaserScan (`/scan`), TF. The TF tree is
`map → odom → base_link → laser`.

## Layout

```
compose.yaml
docker/Dockerfile, entrypoint.sh
src/
  ld06/                         # LD06 driver (package name: ldlidar)
  imu_ros2_device/              # Yahboom serial IMU driver
  stm32_omni_driver/            # cmd_vel -> STM32 PWM
  navbot_docker_bringup/        # launches + configs for the services
third_party/YbImuLib/           # Yahboom vendor python lib
scripts/udev/                   # device symlink rules
```

## Notes / trade-offs

- **Privileged bringup:** the `bringup` service is `privileged` and mounts
  `/dev` so the host udev symlinks are visible. Tighten to explicit `devices:`
  once the device set is fixed.
- **Ephemeral ROS logs:** `ROS_LOG_DIR=/tmp/roslog`; RTAB-Map DB persists under
  `./data/localization` (mounted at `/root/.ros`). The localization launch passes
  `-d`, so each start wipes the DB; drop `-d` to keep maps across restarts.
- **IMU gyro dead-band:** the Yahboom gyro reads 0 at rest and real rates while
  moving. The IMU is used here for `/imu/data`; odometry/SLAM is lidar-only and
  does not depend on it. Fusing IMU into an EKF is part of the nav2 work.
- **Rebuild on code change:** `docker compose build` (the workspace is baked into
  the image; `--symlink-install` keeps intra-workspace deps simple).
