# Drone setup (current, compact)

Snapshot of the working LiDAR/ArduPilot DDS drone stack. Details:
`README.md`, ops notes: `AGENTS.md`.

## Topology

- **FC**: Dake FPV H743 Pro, ArduPilot Copter 4.7.3 with AP_DDS. FC SERIAL6 ↔
  Radxa UART2 `/dev/ttyAS2` @ **1.5 Mbaud** (`SERIAL6_PROTOCOL=45`,
  `SERIAL6_BAUD=1500`).
- **Flight computer**: Radxa Cubie A7S, `radxa@radxa-cubie-a7s.home.arpa`,
  Debian 11 + Docker; repo `/home/radxa/drone_docker` (base navbot is a
  separate `/home/radxa/navbot_docker` checkout).
- **LiDAR**: LD06/LD19, CP210x → `/dev/mylidar`, **230400** (driver is submodule
  `platforms/drone/ros/src/ld06` → `N-rwal/ld06`).
- **GPS/compass** (optional): BZ-251 on SERIAL1 (115200/u-blox) and I2C2
  (`PB10/PB11`, QMC5883).
- **UI**: base navbot only — LXC 120 `navui` (`10.8.0.67`), nginx static UI +
  `/api/` proxy → `http://10.8.0.66:8080` (not the A7S drone stack).
- **Images**: `drone:jazzy`, `drone-micro-ros:jazzy`, `drone-agent:jazzy`.

## Services (`compose.yaml`, project `drone`; containers `navbot-*`)

- `micro-ros`: `drone-micro-ros:jazzy` (micro-ROS agent + `ardupilot_msgs`),
  FC DDS on `/dev/ttyAS2` @ 1.5 Mbaud.
- `bringup`: `ldlidar` (`/scan`), `base_link→laser`, `dds_bridge`
  (`/cmd_vel` → `/ap/cmd_vel`).
- `localization`: ICP (`/odom_icp`) → robot_localization EKF (`/odom`,
  `odom→base_link`); `imu_bridge` (`/ap/imu/experimental/data` → `/imu/data`);
  `vision_bridge` → `/ap/tf` (external nav).
- `navigation` (profile `nav`): `map_server` + AMCL, nav2 (NavFn + MPPI),
  `velocity_smoother`, `goal_pose_bridge`.
- `agent` (profile `nav`): FastAPI on `:8080` (`drone-agent:jazzy`). The
  `navbot-moded` helper/UI notes are from the **base navbot** stack.
- `mapping` (profile `mapping`): RTAB-Map SLAM.

## Control path

`Nav2 → cmd_vel_nav → velocity_smoother → /cmd_vel → dds_bridge →
/ap/cmd_vel` (`TwistStamped`, `frame_id=base_link`, `vx/vy + yaw_rate`,
`vz=0`). FC in **GUIDED** holds altitude from baro. GUIDED requires a position
estimate, provided by external nav: `vision_bridge` sends `/odom` (z=0) as
`/ap/tf`; FC `EK3_SRC1_POSXY=6`, `EK3_SRC1_YAW=6`. Check with
`/ap/pose/filtered` and `/ap/tf`.

## Maps and navigation

- Maps live in `data/localization/maps/<name>.{yaml,pgm,db}`.
- `navbot-moded`'s **Stop & save** promotes the last map to
  `data/localization/navbot_map.{yaml,pgm}`, which is what
  `navigation.launch.py` loads by default, then restarts static nav. Without
  that default file `map_server` fails and nav2 never activates.
- Current map: `maps/layer1` (promoted to `navbot_map`). Nav2 active +
  localized around (0, 0); use UI **Set pose** if the real pose differs.

## UI / API

- Dashboard: `http://10.8.0.67/`; `/api/` → `http://10.8.0.66:8080`.
- A goal is allowed only when `status.mode == "navigation"` and
  `nav2_active == true`. "Navigation mode is required to send goals" means nav2
  is down/unlocalized — check
  `curl http://10.8.0.66:8080/api/v1/status`.
- With nav2 active, the **Maps** drawer can live-load other saved maps.

## Known issues / next

- **Resource pressure** (legacy OPI 2W note; re-check on the A7S): load can
  spike with ICP + nav2 (+ mapping); `planner_server` can miss lifecycle
  heartbeats and nav2 drops. Restart `navigation`; tune ICP/nav2 rates before
  long runs.
- RC not connected (SERIAL5 RCin on the Dake board); unused for now.
- Altitude = baro only; rangefinders not publishing.
- Direct-LiDAR UART is not used; the CP210x USB adapter is the working path.
- `ARMING_SKIPCHK` is a **skip** bitmask (not `-1`; all-checks `2097150`,
  VISION bit 18 `262144`). `RC5_OPTION=165` is the motor e-stop; with no RC it
  latches and blocks ROS arming — set it 0 for bench or hold ch5 high. Reset
  `ARMING_SKIPCHK`/`RC5_OPTION`, set `FS_THR_ENABLE=2` before flight. Props off.
- The A7S drone stack is manual; the base navbot is separate and disabled
  (`navbot-moded.service` disabled). `platforms/drone/scripts/navbot*.service` are not installed.
