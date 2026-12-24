# AGENTS.md

Operational notes for agent sessions working on the **drone** platform of
this repo — the LiDAR/ArduPilot DDS drone stack. Keep secrets out (repo is
public). Shared code is in `core/`; drone assets in `platforms/drone/`.

## Host / repo

- Flight computer: **Radxa Cubie A7S**, Debian 11 (vendor 5.15), host
  `radxa@radxa-cubie-a7s.home.arpa` (sudo password `radxa`; pipe it:
  `echo radxa | sudo -S …`).
- FC: **Dake FPV H743 Pro**, ArduPilot Copter 4.7.3 with AP_DDS. Dev USB is
  `/dev/ttyACM0` on the dev PC; the DDS link is **FC SERIAL6 ↔ Radxa UART2
  `/dev/ttyAS2`** at **1.5 Mbaud** (`SERIAL6_PROTOCOL=45`,
  `SERIAL6_BAUD=1500`).
- Repo: `/home/radxa/drone_docker` on the A7S, branch **`main`** (platform
  `drone`); upstream `git@github.com:N-rwal/navbot_docker.git`. One-time per
  checkout: `echo drone > .platform` (or export `NAVBOT_PLATFORM=drone`) so
  `./nb` selects the drone override. Dev copy on the x86 is `~/navbot_docker`
  or `~/drone_docker`. The A7S has no GitHub write credential; push from the
  x86 or add a token.
- **LiDAR driver is a submodule**: `platforms/drone/ros/src/ld06` → `N-rwal/ld06` (public HTTPS).
  Clone with `--recurse-submodules`; existing checkout:
  `git submodule update --init --recursive`. It is **compiled into the image**,
  so bumping the pointer needs `./nb build`. Edit it in the
  submodule, not in the superproject.
- Images: `drone:jazzy` (compose), `drone-micro-ros:jazzy` (FC DDS agent),
  `drone-agent:jazzy` (agent).

## Stack shape

- Base `compose.yaml` + `platforms/drone/compose.override.yaml` (project
  `drone`). Services: `micro-ros`, `bringup`, `localization` (always);
  `navigation`, `agent` (profile `nav`); `mapping` (profile `mapping`).
  Container names still `navbot-*`.
- `micro-ros`: `drone-micro-ros:jazzy` (micro-ROS agent + `ardupilot_msgs`)
  on `/dev/ttyAS2` @ 1.5 Mbaud.
- `bringup`: `ldlidar` (`/scan`, 230400, `/dev/mylidar`), static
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
  `/ws/install/...` (restart to apply). `ld06` is NOT bind-mounted (rebuild);
  the micro-ROS agent is an image (`./nb build micro-ros`).
- TF: `map→odom→base_link→laser`; `map→odom` from AMCL or RTAB-Map;
  `odom→base_link` from the EKF.

## Deployment (current)

- A7S drone stack: `drone-micro-ros` running; `bringup`/`localization` are
  started manually (`./nb up -d ...`). The `platforms/drone/scripts/navbot*.service`
  units are updated for `radxa` but not installed.
- Base navbot: separate `/home/radxa/navbot_docker` stack — stopped/disabled
  (its `navbot-moded.service` is disabled). Do not run both stacks together.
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
- RC: not connected; SERIAL5 is RCin on the Dake board (`chancount=0`). RC is
  not required for DDS arming.
- Altitude is baro for now; rangefinders are not yet publishing. Use
  `EK3_SRC1_POSZ=2` once one is healthy.

## Common commands

```bash
cd ~/drone_docker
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
./platforms/drone/scripts/install_udev.sh                # /dev/mylidar (removes legacy ldlidar.rules)
./nb build micro-ros           # after Dockerfile/entrypoint changes
./nb build agent               # drone-agent:jazzy (after drone:jazzy)
```

## Gotchas

- udev: `platforms/drone/scripts/udev/lidar.rules` → `/dev/mylidar` is authoritative. The
  submodule also ships `ldlidar.rules` (`/dev/ldlidar`) which is upstream and
  **not installed**; `install_udev.sh` removes any legacy copy.
- FC link is `/dev/ttyAS2` (UART2) @ 1.5 Mbaud. The 24 MHz UART clock cannot
  generate 921600; do not lower it without checking `sunxi_uart_ng` limits.
- Direct-LiDAR UART is not used; the CP210x USB adapter (`/dev/mylidar`) is the
  working path.
- Static nav needs a saved map (`data/localization/navbot_map.yaml`); mapping
  profile saves it, then restart static nav. Do not run both map publishers.
- Frame rates over Wi-Fi need `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
- Rebuild only for node source / submodule changes; config/launch are mounted.
