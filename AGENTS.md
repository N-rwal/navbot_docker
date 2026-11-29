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
  `navigation` (profile `nav`; started at boot by `navbot.service`), and
  `mapping` (profile `mapping`; manual RTAB-Map SLAM session, no restart).
- `src/navbot_docker_bringup/{config,launch}` are bind-mounted read-only over the
  installed image paths, so YAML/launch edits apply on
  `docker compose restart <service>` without a rebuild.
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
  MPPI controller (holonomic/omni, 5 Hz, 15 steps, 4k batch), NavFn planner,
  behaviors, BT navigator,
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
docker compose restart navigation                # reload nav2 YAML (mounted)
docker compose restart localization              # reload ekf.yaml / mode
docker compose build                             # only for node source/Dockerfile
sudo systemctl restart navbot                    # recreate containers via unit
docker compose --profile nav down

# mapping session (keyboard drive)
docker compose stop localization navigation
docker compose --profile mapping up -d mapping   # slam:=true, use_ekf:=false
# ... map_saver_cli -f /root/.ros/navbot_map ...
docker compose stop mapping
docker compose --profile nav up -d localization navigation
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
  reloaded and extended. A *new* map needs
  `sudo rm -f data/localization/navbot_rtabmap.db` (back up the old one first);
  files there are root-owned.
- Mapping profile: stop `localization`+`navigation` first (single odometry/map
  source), then `--profile mapping up -d mapping`; save with `map_saver_cli`.
  Never run `mapping` next to AMCL/map_server.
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
- `velocity_smoother` previously capped `vy` at 0 (killed omni strafe). It now
  allows `[0.5, 0.5, 0.9]`. Keep `vy` non-zero for the omni base.
- MPPI is sensitive to sample count/horizon: 1k samples + 40 steps + tight
  goals produced erratic strafing. Config now follows the nav2 omni example
  (5 Hz, `model_dt 0.2`, `time_steps 15`, `batch_size 4000`, goal `0.10/0.20`,
  `vx_min 0`, TwirlingCritic). 10k samples is too heavy for the Pi 5.
- Driver body minimums are off (they caused lurching). Use per-wheel `min_pwm`
  (50-60) only if the open-loop base stalls at low commands; tune in
  `motor_params.yaml` + `restart bringup`.
- Waypoint accuracy measured ~0.10 m at `xy_goal_tolerance: 0.10` (0.5 m goal
  to `(-0.045,-0.127)`, 0.108 m short). Tighter is limited by the base stopping
  below ~0.1 m/s. Goal is `0.10/0.20`.
- Restarting the `navigation` container resets AMCL to `initial_pose` (0,0).
  Re-seed via `/initialpose`/RViz after any navigation restart, or nav2 will
  drive to the wrong place.
- The Pi has no RTC: `navbot.service` waits for `NTPSynchronized=yes` before
  starting. If containers start before NTP, the clock jump leaves stale TF
  (AMCL drops scans, nav2 throws `Extrapolation Error`); restart the unit once
  the clock is correct.
- The robot IP is DHCP and can change across power cycles (seen `.62` -> `.65`).
  The laptop's Fast DDS `initialPeersList` hardcodes it; reserve it in DHCP or
  update `~/.config/ros2/fastdds_initial_peers.xml` and restart the ros2 daemon.

## Next steps

- Tune MPPI speeds / velocity_smoother limits; costmaps use robot_radius
  0.15 (30 cm diameter) and inflation 0.30 (center approaches ~0.30 m from
  walls; 0.8 m gaps are comfortable).
- Add `twist_mux` to arbitrate teleop vs nav2.
- Validate/tune MPPI Omni strafing (sign + velocity limits) on the base.
- Consider a USB SSD for Docker data-root (SD card is the bottleneck).
