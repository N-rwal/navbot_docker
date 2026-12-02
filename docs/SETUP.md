# Drone setup (current, compact)

Snapshot of the working LiDAR/MAVROS drone stack. Details: `README.md`,
ops notes: `AGENTS.md`.

## Topology

- **FC**: SpeedyBee F405 Mini, ArduPilot Copter 4.7.3. FC UART3 ↔ OPI UART5
  `/dev/ttyS5` @115200 (`SERIAL3_PROTOCOL=2`).
- **Companion**: Orange Pi Zero 2W, `orangepi@10.8.0.66`, Ubuntu 24.04 + Docker
  (1.4 GiB RAM — tight).
- **LiDAR**: LD06/LD19, CP210x → `/dev/mylidar`, **230400** (driver is submodule
  `src/ld06` → `N-rwal/ld06`).
- **UI**: LXC 120 `navui` (`10.8.0.67`, trypticon), nginx static UI + `/api/`
  proxy → `http://10.8.0.66:8080`.
- **Images**: `drone:jazzy`, `drone-agent:jazzy`.

## Services (`compose.yaml`, project `drone`; containers `navbot-*`)

- `bringup`: `ldlidar` (`/scan`), MAVROS `apm.launch`
  (`fcu_url=/dev/ttyS5:115200`), `base_link→laser`, `mavros_bridge`,
  `stream_rates`.
- `localization`: ICP (`/odom_icp`) → robot_localization EKF (`/odom`,
  `odom→base_link`); `vision_bridge` → `/mavros/vision_pose/pose`
  (VisOdom / external nav).
- `navigation` (profile `nav`): `map_server` + AMCL, nav2 (NavFn + MPPI),
  `velocity_smoother`, `goal_pose_bridge`.
- `agent` (profile `nav`): FastAPI on `:8080` (`navbot-agent`). Host helper
  `navbot-moded` on `127.0.0.1:8091` (systemd, **installed/enabled**).
- `mapping` (profile `mapping`): RTAB-Map SLAM.

## Control path

`Nav2 → cmd_vel_nav → velocity_smoother → /cmd_vel → mavros_bridge →
/mavros/setpoint_raw/local` (`FRAME_BODY_OFFSET_NED`, `vx/vy + yaw_rate`,
`vz=0`). FC in **GUIDED** holds altitude from baro. GUIDED requires a position
estimate, provided by VisOdom: `vision_bridge` sends `/odom` (z=0) as
`VISION_POSITION_ESTIMATE`; FC `EK3_SRC1_POSXY=6`. Check with
`/mavros/local_position/pose` tracking `/odom`.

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

- **Resource pressure** (main risk): 1.4 GiB RAM, load can spike high with
  ICP + nav2 (+ mapping); `planner_server` can miss lifecycle heartbeats and
  nav2 drops. Restart `navigation`; tune ICP rate / MPPI batch / costmap rates
  before long runs.
- RC not decoded (S.BUS on `R2/SBUS`; PPM unsupported); unused for now.
- Altitude = baro only; DTS6012M/VL53L1X rangefinders not publishing.
- Direct-LiDAR UART2 attempt abandoned (TX-only + signal-integrity issue); USB
  adapter in use.
- Bench params still set: `ARMING_SKIPCHK=-1`, `FS_THR_ENABLE=0` — reset +
  `FS_THR_ENABLE=2` before flight. Props off for bench.
- Boot: containers use `restart: unless-stopped`; `navbot-moded.service`
  installed/enabled; `navbot.service` not installed.
