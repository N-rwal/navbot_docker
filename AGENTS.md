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

- One image `navbot:jazzy` (ROS 2 Jazzy base + RTAB-Map + imu-tools + nav2 +
  robot_localization). Compose services: `bringup`, `localization`,
  `navigation` (profile `nav`; started at boot by `navbot.service`).
- `bringup`: LD06 (`/scan`), Yahboom IMU + Madgwick (`/imu/data`), STM32 motor
  (`/cmd_vel`), static `base_link→laser` and `base_link→imu_link`. Privileged +
  `/dev` bind mount.
- `localization`: `rtabmap_odom/icp_odometry`. `use_ekf:=false` (current) =
  lidar-only: ICP publishes `/odom` + `odom→base_link`. `use_ekf:=true` feeds
  `/odom_icp` to `robot_localization/ekf_node` (+ `/imu/data`), which owns
  `/odom` + `odom→base_link`. RTAB-Map is off in static mode (`slam:=false`);
  `slam:=true` adds `rtabmap` (`map→odom`, `/map`).
- `navigation`: **static-map mode** (default): `map_server` loads
  `data/localization/navbot_map.yaml` (`/map`) + `amcl` (`map→odom`), then nav2
  DWB controller (holonomic/omni, 4 Hz), NavFn planner, behaviors, BT navigator,
  velocity smoother,
  plus `goal_pose_bridge` (`/goal_pose` -> `/navigate_to_pose`).
  `static_map:=false` runs nav2 on RTAB-Map's `/map` instead (no map_server/AMCL).
- TF: `map → odom → base_link → laser/imu_link` (map→odom from AMCL, or RTAB-Map
  in SLAM mode).
- Modes: static = `localization slam:=false` + `navigation static_map:=true`;
  SLAM = `slam:=true` + `static_map:=false`. Do not run both map publishers.
- Command chain: controller/behaviors -> `cmd_vel_nav` -> velocity_smoother ->
  `/cmd_vel` -> STM32 driver.
- `network_mode: host`, `ipc: host`, DDS `ROS_DOMAIN_ID=0`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Common commands

```bash
cd ~/navbot_docker
docker compose --profile nav up -d               # all services
docker compose ps
docker compose logs -f --tail=50 localization
docker compose logs -f --tail=50 navigation
docker compose build                             # after src/ or Dockerfile changes
sudo systemctl restart navbot                    # recreate containers via unit
docker compose --profile nav down
```

Boot unit: `navbot.service` runs `docker compose --profile nav up -d` and waits
for the serial devices. After a rebuild use `sudo systemctl restart navbot`.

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
- `localization.launch.py` no longer passes `-d`: in SLAM mode the saved DB is
  reloaded and extended. Delete `data/localization/navbot_rtabmap.db` for a
  fresh map.
- Static mode needs `./data/localization` mounted read-only in the navigation
  container (map_server loads `/root/.ros/navbot_map.yaml`). The saved pgm is
  98x74; AMCL starts at map pose `(0,0,0)`.
- TF ownership follows `use_ekf`: `true` -> EKF owns `odom→base_link` and ICP
  publishes `/odom_icp` with `publish_tf=False`; `false` -> ICP publishes
  `/odom` and owns the TF. Never run both at once.
- `compose.yaml` currently pins `use_ekf:=false` (lidar-only) for IMU-fusion
  debugging; flip it back to `true` to re-enable the EKF.
- `goal_pose_bridge` maps `/goal_pose` -> `NavigateToPose`. Jazzy's action goal
  field is `goal.pose` (not `goal.goal`). Use RViz "2D Goal Pose", not the nav2
  panel, from a non-Jazzy PC.
- nav2 and teleop both publish `/cmd_vel`; no `twist_mux` yet.

## Next steps

- Tune DWB speeds / velocity_smoother limits; costmaps use robot_radius
  0.30 and inflation 0.40 (0.8 m gap centerline stays free).
- Add `twist_mux` to arbitrate teleop vs nav2.
- Validate/tune DWB omni strafing (sign + velocity limits) on the base.
- Consider a USB SSD for Docker data-root (SD card is the bottleneck).
