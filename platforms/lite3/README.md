# lite3_docker

Containerized ROS 2 Jazzy navigation stack for the **Deeplab Lite3**
quadruped — the `lite3` platform in the shared `navbot_docker` repo. The
wheeled STM32/Yahboom base is replaced by the Lite3 **UDP link to the motion
host** (`transfer`), an **RPLIDAR S3**, and the motion host's **body IMU**.
The old `rf2o_laser_odometry` + custom `lite3_nav` launch sprawl is gone.

The stack runs **LiDAR ICP odometry** fused with the body IMU in an **EKF**,
and **Nav2** for planar navigation, with **RTAB-Map** for mapping. Velocity
commands go straight to the motion host over UDP via `transfer`.

## Architecture

### Services (`compose.yaml`, `name: lite3`)

| Service | Runs | Publishes / does |
|---|---|---|
| `bringup` | `transfer` (`jetson2motion`/`jetson2app`/`sensor_checker`), `sllidar_s3` (`/scan`), static `base_link→laser`, `heartbeat`, `nav_mode` | `/scan`, `/imu/data`, `/leg_odom`, `/leg_odom2`, `/joint_states`; `/cmd_vel` → UDP motion host; link keepalive + nav-mode/stand-up |
| `localization` | `rtabmap_odom/icp_odometry` → `robot_localization/ekf_node`; static backend `map_server`+`amcl` **or** RTAB-Map SLAM (`slam:=true`) | `/odom_icp`, `/odom`, `odom→base_link`; `/map` + `map→odom` |
| `navigation` (profile `nav`) | nav2 controller/planner/behaviors/BT, `velocity_smoother`, `goal_pose_bridge` | nav2 actions, smoothed `/cmd_vel` |
| `mapping` (profile `mapping`) | RTAB-Map SLAM + ICP (`slam:=true`) | `map→odom` + `/map` for mapping sessions |
| `agent` (profile `nav`) | FastAPI + one rclpy node (`navbot_agent`) | HTTP/JSON on `:8080` (status, pose, maps, goals) |

Container names keep the `navbot-` prefix (`navbot-bringup`, etc.) so the map
helpers and agent work unchanged.

### TF and data flow

```
map --(AMCL | RTAB-Map)--> odom --(EKF)--> base_link --> laser
```

- `icp_odometry` publishes `/odom_icp`; the EKF fuses it with the motion-host
  IMU (`/imu/data`, frame `base_link`) and owns `/odom` + `odom→base_link`
  (`use_ekf:=true`).
- `transfer` publishes robot state from the motion host:
  `/leg_odom` (pose), `/leg_odom2` (`nav_msgs/Odometry`, pose + body
  velocities), `/imu/data`, `/joint_states`.
- Nav2 plans on `map`; `map→odom` comes from AMCL (static map) or RTAB-Map.
- Command chain: controller/behaviors → `cmd_vel_nav` → `velocity_smoother` →
  `/cmd_vel` → `transfer` → UDP motion host.

> Odometry note: the Lite3 motion host already provides **leg odometry**
> (`/leg_odom2`) with pose + body velocities. It currently has no covariance,
> so the first drop keeps the same LiDAR ICP path as navbot_docker. Once
> `transfer` fills the covariance, switch `ekf.yaml` `odom0` to `/leg_odom2`
> and drop `rtabmap_odom/icp_odometry` entirely.

## Requirements

- Docker Engine + Compose v2 on the Lite3 perception host (aarch64 Jetson).
- Host networking (UDP link + DDS discovery) and access to the lidar serial port.
- udev symlink (once): `./platforms/lite3/scripts/install_udev.sh` → `/dev/mylidar`.

## Getting the code

The RPLIDAR driver is a submodule (`platforms/lite3/ros/src/sllidar_ros2` → `N-rwal/sllidar_ros2`):

```bash
git clone --recurse-submodules git@github.com:N-rwal/navbot_docker.git lite3_docker
# existing checkout:
git submodule update --init --recursive
```

`transfer` / `transfer_interfaces` are vendored C++ packages and are
**compiled into the image**.

## Quick start

```bash
./nb build                  # lite3:jazzy (bringup is the build service)
./nb up -d bringup localization
./nb ps
./nb logs -f bringup        # transfer + sllidar + heartbeat
./nb logs -f localization   # icp_odometry + ekf (+ map backend)
```

`bringup`/`localization` config and launch files are bind-mounted over the
installed copies, so edits apply with `./nb restart <service>`; only
node source (`transfer`, `lite3_nodes`) needs a rebuild.

Useful bringup overrides (also in `.env.example`):

| Env | Launch arg | Default |
|---|---|---|
| `LITE3_LIDAR_PORT` | `lidar_port` | `/dev/ttyUSB0` |
| `LITE3_MOTION_IP` | `motion_ip` | `192.168.1.120` |
| `LITE3_NAV_MODE` | `enable_nav_mode` | `true` |

## Mapping and navigation

Static-map mode (default) needs a saved map in `data/localization/`
(container `/root/.ros`). To build one:

```bash
./nb stop localization navigation
./nb --profile mapping up -d mapping
# drive with teleop to cover the room, then:
docker exec navbot-mapping bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
./nb stop mapping
./nb --profile nav up -d localization navigation
```

A reference map from the original `lite3_ws` is installed with the bringup
package (`.../share/navbot_docker_bringup/map/office.*`). To start from it:

```bash
mkdir -p data/localization
cp platforms/lite3/ros/src/navbot_docker_bringup/map/office.pgm data/localization/navbot_map.pgm
sed 's#^image:.*#image: /root/.ros/navbot_map.pgm#' \
  platforms/lite3/ros/src/navbot_docker_bringup/map/office.yaml > data/localization/navbot_map.yaml
```

Nav2 runs `map_server` + AMCL (in `localization`) by default and consumes
`/map` + `map→odom`. Verify lifecycle ACTIVE and costmaps on `/scan`. Use
localization `slam:=true` to run Nav2 directly on RTAB-Map instead.

Goal: publish `/goal_pose` (RViz **2D Goal Pose**) — `goal_pose_bridge` calls
the local `navigate_to_pose` action. Laptop RViz: `ROS_DOMAIN_ID=0`,
`ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, fixed frame `map`.

## Missions

Missions are saved per map (`data/localization/missions/<name>.json`, ordered
`{x,y,yaw}` waypoints) and managed from the GUI Missions drawer or the agent
API (`/api/v1/missions`, execute/pause/resume/cancel/loop). The agent mount is
read-only, so `navbot-moded` owns mission writes/deletes. Running a mission
requires navigation mode, active nav2, localization, the mission's map active,
and no other goal/mission; active missions can loop from waypoint 1.

## Configuration

| File | Purpose |
|---|---|
| `platforms/lite3/ros/src/navbot_docker_bringup/launch/bringup.launch.py` | transfer + RPLIDAR + TFs + heartbeat + nav-mode |
| `platforms/lite3/ros/src/navbot_docker_bringup/launch/localization.launch.py` | ICP, EKF (`use_ekf`), map_server+AMCL or RTAB-Map (`slam`) |
| `platforms/lite3/ros/src/navbot_docker_bringup/launch/navigation.launch.py` | nav2 core + `velocity_smoother` + `goal_pose_bridge` |
| `platforms/lite3/ros/src/navbot_docker_bringup/config/ekf.yaml` | EKF sources (`/odom_icp` + `/imu/data`) |
| `platforms/lite3/ros/src/navbot_docker_bringup/config/nav2_params.yaml` | AMCL, map_server, costmaps/planner/controller (Lite3 footprint) |
| `platforms/lite3/ros/src/lite3_nodes/` | `heartbeat` (UDP keepalive) + `nav_mode` (nav-mode/stand-up) |
| `platforms/lite3/ros/src/transfer/` | UDP ↔ ROS bridge (vendored) |
| `platforms/lite3/ros/src/sllidar_ros2/` | RPLIDAR S3 driver (submodule) |
| `core/ros/src/navbot_goal_bridge/` | `/goal_pose` → `navigate_to_pose` |
| `platforms/lite3/scripts/udev/lidar.rules` | `/dev/mylidar` |
| `compose.yaml` + `platforms/lite3/compose.override.yaml` | services, launch args, DDS env, mounts |

## Layout

```
compose.yaml
platforms/lite3/compose.override.yaml
platforms/lite3/docker/Dockerfile
core/docker/Dockerfile.agent, entrypoint.sh
core/agent/navbot_agent/       # shared HTTP agent (FastAPI + rclpy)
platforms/lite3/ros/src/transfer/                  # UDP <-> ROS bridge (compiled)
platforms/lite3/ros/src/transfer_interfaces/       # MotionSimpleCMD / MotionComplexCMD
platforms/lite3/ros/src/sllidar_ros2/              # RPLIDAR driver submodule
platforms/lite3/ros/src/lite3_nodes/               # heartbeat + nav-mode bring-up
platforms/lite3/ros/src/navbot_docker_bringup/     # launches + configs + reference map
core/ros/src/navbot_goal_bridge/
platforms/lite3/scripts/       # udev + systemd units (moded helper is core/scripts/)
platforms/lite3/docs/
```

## Open items

- Replace ICP odometry with the motion host's leg odometry (`/leg_odom2`) once
  `transfer` sets its covariance; then the ICP node can be dropped.
- Tune costmaps/velocity limits (Lite3 footprint currently 0.60 x 0.40 m,
  `vx_max` 0.5 m/s) for the gait.
- Confirm the RPLIDAR mount TF and the udev VID:PID on the actual unit.
- Optional: camera/AprilTag docking (from the old `lite3_ws` video stack) is not
  included in this drop.
