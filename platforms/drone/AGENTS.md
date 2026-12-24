# AGENTS.md

Operational notes for agent sessions working on the **drone** platform of
this repo — the LiDAR/ArduPilot DDS drone stack. Keep secrets out (repo is
public). Shared code is in `core/`; drone assets in `platforms/drone/`.

## Host / repo

- Flight computer: **Raspberry Pi 5**, Ubuntu 24.04 (aarch64), host
  `vrtb@10.10.0.88` (sudo password `vrtb`; pipe it: `echo vrtb | sudo -S …`).
- FC: **Matek H743-SLIM V3**, ArduPilot Copter 4.7.3 with AP_DDS. Dev USB is
  `/dev/ttyACM0` on the dev PC; the DDS link is **FC SERIAL5 (UART8, `R8`/`T8`)
  ↔ RPi 5 UART0 `/dev/ttyAMA0` (GPIO14/15)** at **1.5 Mbaud**
  (`SERIAL5_PROTOCOL=45`, `SERIAL5_BAUD=1500`). On the Pi keep the serial
  console off: no `console=serial0` in `/boot/firmware/cmdline.txt` and no
  `serial-getty@ttyAMA0`.
- Repo: `/home/vrtb/navbot_docker` on the Pi, branch **`main`** (platform
  `drone`); upstream `git@github.com:N-rwal/navbot_docker.git`. One-time per
  checkout: `echo drone > .platform` (or export `NAVBOT_PLATFORM=drone`) so
  `./nb` selects the drone override. Dev copy on the x86 is `~/navbot_docker`
  or `~/drone_docker`.
- **LiDAR driver is a submodule**: `platforms/drone/ros/src/sllidar_ros2` →
  `N-rwal/sllidar_ros2` (public HTTPS, RPLIDAR S3). Clone with
  `--recurse-submodules`; existing checkout:
  `git submodule update --init --recursive`. It is **compiled into the image**,
  so bumping the pointer needs `./nb build`. Edit it in the submodule, not in
  the superproject. The old LD06 submodule remains in-tree but is removed from
  the drone image build (`Dockerfile`: `rm -rf /ws/src/ld06`).
- Images: `drone:jazzy` (compose), `drone-micro-ros:jazzy` (FC DDS agent),
  `drone-agent:jazzy` (agent).

## Stack shape

- Base `compose.yaml` + `platforms/drone/compose.override.yaml` (project
  `drone`). Services: `micro-ros`, `bringup`, `localization` (always);
  `navigation`, `agent` (profile `nav`); `mapping` (profile `mapping`).
  Container names still `navbot-*`.
- `micro-ros`: `drone-micro-ros:jazzy` (micro-ROS agent + `ardupilot_msgs`)
  on `/dev/ttyAMA0` @ 1.5 Mbaud.
- `bringup`: `sllidar_s3` (`/scan`, 1000000, `/dev/mylidar`), static
  `base_link→laser`, `dds_bridge` (`/cmd_vel` → `/ap/cmd_vel`).
- `localization`: ICP (`/odom_icp`) → EKF (`/odom`, `odom→base_link`,
  `use_ekf:=true`, IMU from `imu_bridge` on `/imu/data`); `vision_bridge` →
  `/ap/tf` (`odom→base_link`, z forced 0) = FC external nav. `slam:=true` adds
  RTAB-Map (`map→odom`, `/map`).
- `navigation`: `map_server` + AMCL (static) or RTAB-Map map; nav2
  controller/planner/behaviors/BT/velocity_smoother; `goal_pose_bridge`.
  Chain: controller → `cmd_vel_nav` → velocity_smoother → `/cmd_vel` →
  `dds_bridge` → `/ap/cmd_vel`.
- `/cmd_vel` → `dds_bridge` → `/ap/cmd_vel` is a **body-velocity** command:
  `linear.x` forward, `linear.y` left, `angular.z` yaw-rate; `linear.z`
  ignored (FC holds altitude). Only published while **armed + GUIDED**, 20 Hz,
  0.5 s watchdog.
- `drone_bridge` source and bringup `config/`+`launch/` are bind-mounted over
  `/ws/install/...` (restart to apply). `sllidar_ros2` is NOT bind-mounted
  (rebuild); the micro-ROS agent is an image (`./nb build micro-ros`).
- TF: `map→odom→base_link→laser`; `map→odom` from AMCL or RTAB-Map;
  `odom→base_link` from the EKF.

## Deployment (current)

- Pi 5 drone stack: `micro-ros`/`bringup`/`localization` are started manually
  (`./nb up -d ...`). The `platforms/drone/scripts/navbot*.service` units are
  updated for `vrtb`/`/home/vrtb/navbot_docker` but not installed.
- Do not run another navbot checkout/stack alongside the drone stack on this host.
- The UI/LXC 120 `navui` (`10.8.0.67`) and `10.8.0.66` notes below are the
  **base navbot** deployment, not this drone checkout.
- Maps: saved to `data/localization/maps/<name>`; on **Stop & save**
  `navbot-moded` promotes it to `data/localization/navbot_map.{yaml,pgm}`
  (the default `navigation.launch.py` map) and restarts static nav.
- A UI goal needs `mode=="navigation"` and `nav2_active==true`; otherwise it
  shows "Navigation mode is required". Check
  `curl http://10.8.0.66:8080/api/v1/status`.
- **Resource pressure**: 1.4 GiB RAM / high CPU with ICP+nav2; `planner_server`
  can miss heartbeats and nav2 drops. `./nb restart navigation`
  recovers; tune before long runs.
- Full snapshot: `docs/SETUP.md`.

## FC / safety (bench)

- External nav: `VISO_TYPE=1`, `EK3_SRC1_POSXY=6`, `EK3_SRC1_YAW=6`,
  `EK3_SRC1_POSZ=1` (baro). Healthy if `/ap/pose/filtered` and `/ap/tf` are
  fresh. `VisOdom: not healthy` = no fresh `/ap/tf`.
- `ARMING_SKIPCHK` is a **skip** bitmask (not `-1`): all-checks = `2097150`;
  VISION = bit 18 (`262144`). `RC5_OPTION=165` is the motor e-stop; with no RC
  it latches low and blocks ROS arming — set it 0 for bench or hold ch5 high.
  Reset `ARMING_SKIPCHK`/`RC5_OPTION` and set `FS_THR_ENABLE=2` before flight.
- **Props off** for any motor/arming/motor-test work. A FC reboot can briefly
  twitch motors (ESC re-init); treat it like a power cycle.
- GPS/compass (optional): BZ-251 on SERIAL1 (115200/u-blox) and I2C2
  (`PB10/PB11`, QMC5883). Bench arming without a GPS fix needs the GPS check
  skipped; without either, handle the e-stop/RC checks above.
- RC: not connected; SERIAL7 is RCin on the Matek board (`chancount=0`). RC is
  not required for DDS arming.
- Altitude is baro for now; rangefinders are not yet publishing. Use
  `EK3_SRC1_POSZ=2` once one is healthy.

## Common commands

```bash
cd ~/navbot_docker
./nb build                     # drone:jazzy + drone-micro-ros:jazzy
./nb up -d micro-ros bringup localization
./nb --profile nav up -d       # + navigation + agent
./nb --profile mapping up -d mapping
./nb ps
./nb logs -f --tail=80 micro-ros
./nb logs -f --tail=80 bringup
./nb logs -f --tail=80 localization
./nb restart localization      # reload ekf.yaml / launch
./nb restart navigation        # reload nav2 YAML
./platforms/drone/scripts/install_udev.sh                # /dev/mylidar (RPLIDAR S3; removes legacy ldlidar.rules)
./nb build micro-ros           # after Dockerfile/entrypoint changes
./nb build agent               # drone-agent:jazzy (after drone:jazzy)
```

## Gotchas

- **DDS is localhost-only per robot.** All stacks use `network_mode: host`
  + `ROS_DOMAIN_ID=0` + `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` +
  `ROS_LOCALHOST_ONLY=1` (the micro-ROS agent uses the loopback-only FastDDS
  profile). This keeps `/tf`, `/scan`, `/map` local to each robot so robots on
  the same LAN cannot mix; external clients use the HTTP API/UI instead.

- udev: `platforms/drone/scripts/udev/lidar.rules` → `/dev/mylidar` is authoritative;
  it maps both CP210x (`10c4:ea60`) and CH340 (`1a86:7523`) adapters for the
  RPLIDAR S3. The old ld06 submodule ships `ldlidar.rules` (`/dev/ldlidar`)
  which is **not installed**; `install_udev.sh` removes any legacy copy.
- FC link is `/dev/ttyAMA0` (Pi 5 UART0, GPIO14/15) @ 1.5 Mbaud; FC SERIAL5
  (UART8) must be `SERIAL5_PROTOCOL=45`, `SERIAL5_BAUD=1500`. The Pi serial
  console must be disabled or it spams/fights the DDS port.
- Direct-LiDAR UART is not used; the CP210x USB adapter (`/dev/mylidar`) is the
  working path.
- Static nav needs a saved map (`data/localization/navbot_map.yaml`); mapping
  profile saves it, then restart static nav. Do not run both map publishers.
- Rebuild only for node source / submodule changes; config/launch are mounted.
