# AGENTS.md

Operational notes for agent sessions working on **this** repo (navbot Docker
stack on the Raspberry Pi 5). Keep secrets out (repo is public).

## Host / repo

- Robot host: Raspberry Pi 5, Ubuntu 24.04 aarch64; user `vrtb` (sudo).
- Repo on the robot: `~/navbot_docker` (git, upstream
  `git@github.com:N-rwal/navbot_docker.git`, branch `main`).
- Validated native fallback stack lives outside this repo (a separate
  workspace); this repo is the containerized replacement.

## Stack shape

- One image `navbot:jazzy` (ROS 2 Jazzy base + RTAB-Map + imu-tools, workspace
  baked in). Compose services: `bringup`, `localization`, `navigation` (profile
  `nav`, placeholder).
- `bringup`: LD06 (`/scan`), Yahboom IMU + Madgwick (`/imu/data`), STM32 motor
  (`/cmd_vel`), static `base_link→laser`. Privileged + `/dev` bind mount.
- `localization`: `rtabmap_odom/icp_odometry` (`odom→base_link`, `/odom`) +
  `rtabmap_slam/rtabmap` (`map→odom`, `/map`). Lidar-only, no wheel encoders.
- TF: `map → odom → base_link → laser`.
- `network_mode: host`, `ipc: host`, DDS `ROS_DOMAIN_ID=0`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Common commands

```bash
cd ~/navbot_docker
docker compose up -d bringup localization
docker compose ps
docker compose logs -f --tail=50 localization
docker compose build && docker compose up -d     # after src/Dockerfile changes
docker compose down
```

Laptop RViz: `export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Devices

`/dev/mylidar` (LD06, CP210x 10c4:ea60), `/dev/myimu` (Yahboom, CH340
1a86:7523), `/dev/ttyACM0` (STM32). Installed by `scripts/install_udev.sh`.

## Gotchas (see docs/TROUBLESHOOTING.md)

- Build only on the `bringup` service (one image tag) or the build collides.
- Dockerfile: plain `colcon build --base-paths src`; never `--symlink-install`
  together with `rm -rf build`.
- Don't Ctrl-C a first `docker run`/`build` mid-unpack (containerd image store,
  slow SD card); a corrupted image needs `docker rmi -f navbot:jazzy` + rebuild.
- Avoid `pkill -f 'docker compose up'` in a shell containing that literal (it
  can kill itself). Kill by PID; restart `containerd`/`docker` to clear phantoms.
- The Yahboom gyro dead-bands at rest (0) and works while moving; accel is
  published in m/s^2.
- `-d` in `localization.launch.py` wipes the RTAB-Map DB each start.

## Next steps

- Add `robot_localization` EKF (ICP odom + IMU yaw/vyaw) and nav2 behind the
  `navigation` service.
- Consider a USB SSD for Docker data-root (SD card is the bottleneck).
