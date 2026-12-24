# AGENTS.md

Operational notes for agent sessions working on the **lite3** platform of this
repo — the Deeplab Lite3 navigation stack. Keep secrets out (repo may be
public). Shared code is in `core/`; lite3 assets in `platforms/lite3/`.

## Host / repo

- Runs on the **Lite3 perception host** (aarch64 Jetson, Ubuntu 24.04). Repo at
  `~/lite3_docker`, branch **`main`** (platform `lite3`), upstream
  `git@github.com:N-rwal/navbot_docker.git`. One-time per checkout:
  `echo lite3 > .platform` (or export `NAVBOT_PLATFORM=lite3`) so `./nb` selects
  the lite3 override.
- The stack talks over **UDP to the motion host** at `192.168.1.120:43893`
  (local ports 43897/43899). Host networking is mandatory.
- **RPLIDAR driver is a submodule**: `platforms/lite3/ros/src/sllidar_ros2` → `N-rwal/sllidar_ros2`.
  Clone with `--recurse-submodules`.
- `transfer` / `transfer_interfaces` are vendored C++ packages. They are
  **compiled into the image**; editing them needs `./nb build`.
- Images: `lite3:jazzy` (compose), `lite3-agent:jazzy` (agent).

## Stack shape

- Base `compose.yaml` + `platforms/lite3/compose.override.yaml` (project
  `lite3`). Services: `bringup`, `localization`
  (always); `navigation`, `agent` (profile `nav`); `mapping` (profile
  `mapping`). Container names stay `navbot-*` so `core/scripts/navbot-moded.py`
  works unchanged.
- `bringup`: `transfer` (`jetson2motion`/`jetson2app`/`sensor_checker`),
  `sllidar_s3` (`/scan`), static `base_link→laser`, `heartbeat` (UDP keepalive
  at 2 Hz), `nav_mode` (nav-mode 0x21010C03 + stand-up 0x21010202 once).
- `localization`: ICP (`/odom_icp`) → EKF (`/odom`, `odom→base_link`,
  `use_ekf:=true`, IMU `/imu/data`). `slam:=false` runs `map_server`+AMCL here;
  `slam:=true` runs RTAB-Map (`map→odom`, `/map`). nav2 core stays up across
  both.
- `navigation`: nav2 controller/planner/behaviors/BT/`velocity_smoother`;
  always `static_map:=false` (consumes `/map` + `map→odom` from
  `localization`); `goal_pose_bridge`.
- Chain: controller → `cmd_vel_nav` → velocity_smoother → `/cmd_vel` →
  `transfer` → UDP motion host.
- TF: `map→odom→base_link→laser`; `map→odom` from AMCL or RTAB-Map;
  `odom→base_link` from the EKF.
- Missions: `data/localization/missions/<name>.json` (`name`, bound `map`,
  ordered `{x,y,yaw}` waypoints). The agent reads `/data` ro; saves/deletes go
  through `navbot-moded`. Execution requires navigation mode, active nav2, a
  localized robot, the mission's map active, and no other goal/mission. Active
  missions support pause/resume/cancel and looping.

## Odometry (important)

- The motion host streams leg odometry: `transfer` → `/leg_odom` (pose) and
  `/leg_odom2` (`nav_msgs/Odometry`, pose + body velocities). It has **no
  covariance**, so `robot_localization` rejects it today. The first drop keeps
  **LiDAR ICP** (`rtabmap_odom/icp_odometry`) as `odom0`.
- To switch: fill `pose.covariance`/`twist.covariance` in
  `platforms/lite3/ros/src/transfer/src/Jetson2Motion.cpp`, point `ekf.yaml` `odom0` at
  `/leg_odom2`, remove the `icp_odometry` nodes from `localization.launch.py`.
- The old `rf2o_laser_odometry` is intentionally **not** carried over.

## Common commands

```bash
cd ~/lite3_docker
./nb build                     # lite3:jazzy
./nb up -d bringup localization
./nb --profile nav up -d       # + navigation + agent
./nb --profile mapping up -d mapping
./nb ps
./nb logs -f --tail=80 bringup
./nb logs -f --tail=80 localization
./nb restart localization      # reload ekf.yaml / launch
./nb restart navigation        # reload nav2 YAML
./platforms/lite3/scripts/install_udev.sh                # /dev/mylidar (RPLIDAR S3)
./nb build agent               # lite3-agent:jazzy

# missions (agent API)
curl -s http://127.0.0.1:8080/api/v1/missions
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/<name>/execute
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/<name>/cancel
```

## Gotchas

- **UDP keepalive**: without `heartbeat` the motion host drops the perception
  link. `nav_mode` must run to accept `/cmd_vel` (nav/auto) and stand up.
- `/cmd_vel` is body velocity: `linear.x` forward, `linear.y` left, `angular.z`
  yaw-rate. The Lite3 is omni-capable; nav2 uses the MPPI Omni model.
- Lidar udev: `platforms/lite3/scripts/udev/lidar.rules` maps both CP210x (10c4:ea60) and CH340
  (1a86:7523) to `/dev/mylidar`. Verify the actual VID:PID on the unit.
- Reference map: `share/navbot_docker_bringup/map/office.*`; copy into
  `data/localization/navbot_map.{pgm,yaml}` (yaml `image:` must be the container
  path `/root/.ros/navbot_map.pgm`). Fresh mapping saves to `data/localization`.
- Image size: `rtabmap` (via `rtabmap-odom`/`rtabmap-slam`) pulls PCL, so the
  image is a few GB. Base is `ros:jazzy-ros-base`; don't add the heavy
  `rtabmap-ros` metapackage (Realsense/RViz/Qt dead weight).
- Air-gapped/slow links: `./nb build` spends most of its time in
  `apt` downloading ROS packages (network-bound, low CPU — not hung).
