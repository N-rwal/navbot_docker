# AGENTS.md

Operational notes for agent sessions working on **this** repo — the LiDAR/MAVROS
drone stack (fork of `navbot_docker`). Keep secrets out (repo is public).

## Host / repo

- Drone companion: **Orange Pi Zero 2W**, Ubuntu 24.04 aarch64, host
  `orangepi@10.8.0.66` (sudo password `orangepi`; pipe it:
  `echo orangepi | sudo -S …`).
- FC: **SpeedyBee F405 Mini**, ArduPilot Copter 4.7.3. Dev USB is
  `/dev/ardupilot`; drone link is FC **UART3 ↔ OPI UART5 `/dev/ttyS5`**
  (115200, `SERIAL3_PROTOCOL=2`).
- Repo on the OPI: `~/drone_docker`; branch **`drone`**; upstream
  `git@github.com:N-rwal/navbot_docker.git`. Dev copy on the x86 is
  `~/drone_docker`, same branch. `main` = upstream navbot (do not touch).
- **LiDAR driver is a submodule**: `src/ld06` → `N-rwal/ld06` (public HTTPS).
  Clone with `--recurse-submodules`; existing checkout:
  `git submodule update --init --recursive`. It is **compiled into the image**,
  so bumping the pointer needs `docker compose build`. Edit it in the
  submodule, not in the superproject.
- Images: `drone:jazzy` (compose), `drone-agent:jazzy` (agent).

## Stack shape

- `compose.yaml` has `name: drone`. Services: `bringup`, `localization`
  (always); `navigation`, `agent` (profile `nav`); `mapping` (profile
  `mapping`). Container names still `navbot-*`.
- `bringup`: `ldlidar` (`/scan`, 230400, `/dev/mylidar`), MAVROS `apm.launch`
  (`fcu_url=/dev/ttyS5:115200`), static `base_link→laser`, `mavros_bridge`,
  `stream_rates`.
- `localization`: ICP (`/odom_icp`) → EKF (`/odom`, `odom→base_link`,
  `use_ekf:=true`, IMU remapped to `/mavros/imu/data`); `vision_bridge` →
  `/mavros/vision_pose/pose` (frame `map`, z forced 0) = FC external nav.
  `slam:=true` adds RTAB-Map (`map→odom`, `/map`).
- `navigation`: `map_server` + AMCL (static) or RTAB-Map map; nav2
  controller/planner/behaviors/BT/velocity_smoother; `goal_pose_bridge`.
  Chain: controller → `cmd_vel_nav` → velocity_smoother → `/cmd_vel` →
  `mavros_bridge` → `/mavros/setpoint_raw/local`.
- `/cmd_vel` is a **body-velocity** command: `linear.x` forward, `linear.y`
  left, `angular.z` yaw-rate; `linear.z` ignored (FC holds altitude). Only
  published while **armed + GUIDED**, 20 Hz, 0.5 s watchdog.
- `drone_bridge` source and bringup `config/`+`launch/` are bind-mounted over
  `/ws/install/...` (restart to apply). `ld06` is NOT bind-mounted (rebuild).
- TF: `map→odom→base_link→laser`; `map→odom` from AMCL or RTAB-Map;
  `odom→base_link` from the EKF.

## Deployment (current)

- On the OPI: `navbot-agent` running (`drone-agent:jazzy`) on `:8080`; host
  helper `navbot-moded.service` installed/enabled on `127.0.0.1:8091`.
- UI: LXC 120 `navui` (`10.8.0.67` on trypticon), nginx static UI + `/api/`
  proxy → `http://10.8.0.66:8080`.
- Maps: saved to `data/localization/maps/<name>`; on **Stop & save**
  `navbot-moded` promotes it to `data/localization/navbot_map.{yaml,pgm}`
  (the default `navigation.launch.py` map) and restarts static nav.
- A UI goal needs `mode=="navigation"` and `nav2_active==true`; otherwise it
  shows "Navigation mode is required". Check
  `curl http://10.8.0.66:8080/api/v1/status`.
- **Resource pressure**: 1.4 GiB RAM / high CPU with ICP+nav2; `planner_server`
  can miss heartbeats and nav2 drops. `docker compose restart navigation`
  recovers; tune before long runs.
- Full snapshot: `docs/SETUP.md`.

## FC / safety (bench)

- External nav: `VISO_TYPE=1`, `EK3_SRC1_POSXY=6`, `EK3_SRC1_YAW=6`,
  `EK3_SRC1_POSZ=1` (baro). Healthy if `/mavros/local_position/pose` tracks
  `/odom`. `VisOdom: not healthy` = no fresh `VISION_POSITION_ESTIMATE`.
- `ARMING_SKIPCHK=-1` is bench-only; the VISION check is **bit 18**
  (`65535` is only bits 0–15). Reset it and set `FS_THR_ENABLE=2` before flight.
- **Props off** for any motor/arming/motor-test work. A FC reboot can briefly
  twitch motors (ESC re-init); treat it like a power cycle.
- RC: S.BUS on the `R2/SBUS` pad, PPM unsupported by this FC, currently not
  decoded (`chancount=0`). RC is not required for MAVLink arming.
- Altitude is baro for now; rangefinders (DTS6012M on SERIAL6, VL53L1X on I2C)
  are not yet publishing. Use `EK3_SRC1_POSZ=2` once one is healthy.

## Common commands

```bash
cd ~/drone_docker
docker compose build                     # drone:jazzy
docker compose up -d bringup localization
docker compose --profile nav up -d       # + navigation + agent
docker compose --profile mapping up -d mapping
docker compose ps
docker compose logs -f --tail=80 bringup
docker compose logs -f --tail=80 localization
docker compose restart localization      # reload ekf.yaml / launch
docker compose restart navigation        # reload nav2 YAML
./scripts/install_udev.sh                # /dev/mylidar (removes legacy ldlidar.rules)
docker compose build agent               # drone-agent:jazzy (after drone:jazzy)
```

## Gotchas

- udev: `scripts/udev/lidar.rules` → `/dev/mylidar` is authoritative. The
  submodule also ships `ldlidar.rules` (`/dev/ldlidar`) which is upstream and
  **not installed**; `install_udev.sh` removes any legacy copy.
- Direct-UART option: enable `ph-uart2` (UART2, PH5/PH6 free) in
  `/boot/orangepiEnv.txt` → `/dev/ttyS2`; then change the lidar port/symlink.
  `ph-uart5` (PH2/PH3) is the FC link — do not disturb it.
- Static nav needs a saved map (`data/localization/navbot_map.yaml`); mapping
  profile saves it, then restart static nav. Do not run both map publishers.
- Frame rates over Wi-Fi need `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
- Rebuild only for node source / submodule changes; config/launch are mounted.
