# Operations

## Daily start/stop

```bash
cd navbot_docker
docker compose --profile nav up -d
docker compose ps
docker compose logs -f --tail=50 localization
docker compose logs -f --tail=50 navigation
docker compose --profile nav down
```

At boot the `navbot.service` unit starts all three services (see *Reboot
behaviour*). Individual service:
```bash
docker compose --profile nav up -d navigation
docker compose restart localization
docker compose logs -f bringup
```

## Build / update workflow

The ROS workspace is baked into the image (`navbot:jazzy`). After changing
anything under `src/` or `docker/Dockerfile`:

```bash
docker compose build          # builds once, on the bringup service
sudo systemctl restart navbot # recreate all services through the boot unit
```

Changing only `compose.yaml` (env, mounts, command) does not need a build:
```bash
docker compose up -d          # recreates as needed
```

First build / first run after a store change can be slow: Docker's containerd
image store unpacks layer tarballs (gzip) on the SD card. Let it finish; do not
Ctrl-C mid-unpack.

## Verifying the stack

From the Pi or a laptop with the same DDS settings:

```bash
ros2 topic list | grep -E '^/(scan|odom_icp|odom|map|cmd_vel)$'
ros2 topic hz /scan          # ~10 Hz (LD06)
ros2 topic hz /odom_icp      # ~10 Hz (ICP)
ros2 topic hz /odom          # ~30 Hz (EKF: ICP + IMU)
ros2 topic echo /map --once --field info --qos-durability transient_local
ros2 topic echo /amcl_pose --once --field pose.pose.position
ros2 run tf2_ros tf2_echo map odom         # AMCL (static mode)
ros2 run tf2_ros tf2_echo odom base_link   # EKF output
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /global_costmap/costmap --once --field info  # 98x74 static map
```

nav2 health: `docker compose logs -f navigation` should end with
`Managed nodes are active`; the action servers are `/navigate_to_pose`,
`/compute_path_to_pose`, `/follow_path`.

Inside a container:
```bash
docker exec -it navbot-localization bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
ros2 node list
```

## HTTP agent (pose, maps, goals)

The `agent` service (profile `nav`, started at boot) serves an HTTP/JSON API on
`0.0.0.0:8080`. It is FastAPI + one small `rclpy` node, with no rosbridge, no
Docker socket and no per-request `ros2` CLI calls. Source is
`agent/navbot_agent/`; image is `docker/Dockerfile.agent` (`FROM navbot:jazzy`
plus FastAPI/uvicorn, no colcon rebuild).

```bash
cd ~/navbot_docker
docker compose build agent
docker compose --profile nav up -d agent
docker compose logs -f agent
curl -s http://127.0.0.1:8080/api/v1/healthz
curl -s http://127.0.0.1:8080/api/v1/status | python3 -m json.tool
curl -s http://127.0.0.1:8080/api/v1/pose
curl -s http://127.0.0.1:8080/api/v1/maps
curl -o /tmp/map.png http://127.0.0.1:8080/api/v1/maps/navbot_map/preview.png

# goal at map x=0.5, y=0.0, facing +x; cancel with /cancel (alias /stop)
curl -s -X POST -H 'Content-Type: application/json' \
  -d '{"x":0.5,"y":0.0,"yaw":0.0,"frame":"map"}' \
  http://127.0.0.1:8080/api/v1/goal
curl -s -X POST http://127.0.0.1:8080/api/v1/cancel
```

| Endpoint | Notes |
|---|---|
| `/api/v1/healthz` | always unauthenticated |
| `/api/v1/status` | mode, `nav2_active`, `localized`, live pose, active map, topic/TF ages, goal state |
| `/api/v1/pose` | TF-composed map pose (falls back to `/amcl_pose`) |
| `/api/v1/maps`, `/api/v1/maps/{name}/preview.png` | cached PGM→PNG; preview supports P5/P2 |
| `POST /api/v1/goal` (`x,y,yaw,frame`) | `202` queued; rejects if not navigation/localized/active goal/outside map |
| `POST /api/v1/cancel` (alias `/stop`) | cancel active goal + ~1 s zero-`cmd_vel` burst |
| `POST /api/v1/initialpose` | `{x,y,yaw}` -> AMCL `/initialpose` (normalized quat) |
| `GET /api/v1/map/live.png` | live `/map` as PNG (UI live mapping) |
| `POST /api/v1/maps/{name}/load` | live `map_server/load_map`; re-seed AMCL after |
| `GET /api/v1/mapping` | helper session + container status |
| `POST /api/v1/mapping/start` | `{name, expand}`; new map or extend an existing DB |
| `POST /api/v1/mapping/stop` | save map, stop mapping, restart navigation |
| `/openapi.json`, `/docs` | schema/docs |

- `mode` = `navigation` (map_server/AMCL), `mapping` (rtabmap publisher), `idle`
  or `unknown`, inferred from `/map` publishers + the nav2 lifecycle service.
- Pose comes from composing `/tf` (`map→odom` + `odom→base_link`), so a 2 Hz UI
  gets a live marker. `/amcl_pose` only updates after `update_min_d` /
  `update_min_a`, so `topics.amcl_age_s` grows while a stationary robot is still
  localized. AMCL resets to `(0,0)` on a navigation restart; re-seed after one.
- `localized` requires a fresh `map→odom` TF (AMCL or RTAB-Map).
- Goals are rejected while another goal is active; cancel first. The agent never
  publishes non-zero velocity itself. There is still no `twist_mux`, so teleop
  and nav2 can both write `/cmd_vel`; keep the robot supervised.
- `topics.amcl_age_s` uses the latched message header stamp; the TF ages come
  from `/tf` (`map→odom`, `odom→base_link`) so a stuck AMCL shows up as stale.
  `map_age_s` is only set for live SLAM/mapping maps (the static map is latched
  and published once).
- Auth is off by default. Because `/goal` moves the robot, set
  `NAVBOT_API_TOKEN` in `.env` before exposing the API beyond a trusted LAN; a
  reverse proxy/UI can add the bearer header server-side.
  `NAVBOT_API_CORS_ORIGINS` is only needed if a browser calls the agent directly.
  `.env` is gitignored.
- A separate nginx LXC (`navui.home.arpa`) serves a small UI and proxies `/api/`
  same-origin (no CORS needed); it resolves the robot via `rpi5.home.arpa`.
- Agent source changes: `docker compose build agent` then
  `docker compose --profile nav up -d agent` (compose changes:
  `sudo systemctl restart navbot`).
- Measured with TF pose + 2 Hz UI polling: ~7–8% of one core, ~75 MB RSS.
  `docker stats` includes any `docker exec ... ros2` probes you run in that
  container.

## Map management (create / expand / select)

Map files live in `data/localization` (new maps under `data/localization/maps/`).
Each new/expanded map has an RTAB-Map DB next to its YAML/PGM; `GET /maps`
reports `db` and `expandable`. `navbot_map` is backed by
`navbot_rtabmap.db`; new maps use `maps/<name>.db`.

- **New maps stay in their SLAM frame.** Do not rotate/anchor a saved map into
  the previous map's frame: Nav2's costmap and AMCL assume a zero origin yaw.
  A non-zero `origin[2]` makes the map appear free while the global costmap
  marks the robot in an obstacle, and planners fail. Use **Set pose** after
  loading a new or expanded map. The UI draws maps exactly as stored and
  transforms markers/clicks through the origin.

Mapping and saving are host-side because they need `docker compose`. The
systemd helper `navbot-moded` runs as `vrtb`, binds `127.0.0.1:8091`, and only
exposes start/stop/save. The agent container has host networking and calls it;
the agent still has no `docker.sock`.

Install once on the robot (as `vrtb` with sudo):
```bash
cd ~/navbot_docker
sudo cp scripts/navbot-moded.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now navbot-moded
sudo systemctl status navbot-moded --no-pager
curl -s http://127.0.0.1:8091/healthz
```

API workflow:
```bash
# create a new map: stops localization/navigation, starts RTAB-Map
curl -s -X POST -H 'Content-Type: application/json' \
  -d '{"name":"kitchen","expand":false}' \
  http://127.0.0.1:8080/api/v1/mapping/start

# drive with teleop, then stop: saves maps/kitchen.{yaml,pgm}, stops
# mapping, and restarts localization + navigation
curl -s -X POST -H 'Content-Type: application/json' \
  -d '{"name":"maps/kitchen"}' \
  http://127.0.0.1:8080/api/v1/mapping/stop

# extend a map that has a DB
curl -s -X POST -H 'Content-Type: application/json' \
  -d '{"name":"maps/kitchen","expand":true}' \
  http://127.0.0.1:8080/api/v1/mapping/start

# load a map into the running map_server
curl -s -X POST http://127.0.0.1:8080/api/v1/maps/maps/kitchen/load
```

- The `mapping` profile uses `database_path:=${NAVBOT_MAP_DB}`; `navbot-moded`
  sets it per session. With no env it falls back to
  `/root/.ros/navbot_rtabmap.db`.
- **Stop & save** retries `map_saver_cli` (20 s subscription timeout) because
  DDS discovery on the Pi can miss the first short window.
- **Stop & save** runs `map_saver_cli` in `navbot-mapping`, stops that profile,
  then starts `bringup`, `localization`, and `navigation`. `navbot.service` and
  the helper both leave the agent running.
- Mapping stop / navigation restart resets AMCL to its configured
  `initial_pose` (0,0). Use the UI **Set pose** (click-drag position+heading) or
  RViz **2D Pose Estimate** before sending goals. Loading a different map live
  also effectively requires re-localization.
- Live mapping is served by `GET /api/v1/map/live.png`: the agent renders the
  current `/map` OccupancyGrid; the UI refreshes it about once per second and
  overlays the TF pose. RViz is optional, not required for mapping.
- The UI **Maps** drawer does the same operations: list/select, new map, expand,
  and Stop & save.
- `navbot-moded` session state is kept in `/tmp/navbot-moded-session.json`;
  `/api/v1/mapping` exposes it (useful after a UI reload).

## Navigation modes

nav2 core (`navigation`) always runs (`static_map:=false`) and consumes `/map` +
`map→odom` from the `localization` container, so mode switches never restart
nav2. Only the light `localization` backend swaps:

- **Static (default)**: `localization` runs `slam:=false` (ICP + `map_server` +
  `amcl`) and loads the `data/localization/active_map.yaml` pointer (the map
  selected via `navbot-moded`). AMCL starts at map pose `(0,0,0)`.
- **Odometry source**: `use_ekf:=false` (current) = lidar ICP only, publishing
  `/odom` + `odom→base_link`; `use_ekf:=true` = ICP + IMU via
  `robot_localization` (ICP publishes `/odom_icp`, EKF owns the TF).
- **Exploration / SLAM**: `localization` runs `slam:=true` (RTAB-Map owns
  `map→odom` and `/map`). `navbot-moded` uses this as the boot fallback when no
  map exists and via `POST /api/v1/exploration/start|stop`.
- **Mapping**: the `mapping` profile container runs RTAB-Map; nav2 keeps running.

The launch args come from env that `navbot-moded` sets (`NAVBOT_SLAM`,
`NAVBOT_STATIC_MAP`, `NAVBOT_MAP_YAML`, `NAVBOT_USE_EKF`) over the `compose.yaml`
defaults. `navbot-moded` reconciles the boot mode on a fresh boot (active map ->
static, no map -> exploration). Never run RTAB-Map and map_server/AMCL together,
nor two odometry TF owners (duplicate `/map`/`map→odom` or `odom→base_link`).

## Data persistence

RTAB-Map's database lives in `./data/localization` (host), mounted at
`/root/.ros`. It is only used in SLAM mode (`slam:=true`); the launch no longer
passes `-d`, so the database is **reloaded and extended**. Delete
`data/localization/navbot_rtabmap.db` for a fresh map.

## Saving the map

Export the current 2D grid to standard pgm/yaml (lands in
`data/localization/`). Run this in whichever container is publishing `/map`:

```bash
docker exec navbot-localization bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
```

In static mode, `map_server` loads the `active_map.yaml` pointer on the next
restart, so select the saved map (`navbot-moded /maps/select`, or the agent
`POST /api/v1/maps/<name>/load`). In exploration/SLAM mode nav2 consumes
RTAB-Map's live `/map` instead.

## Switching maps live

In AMCL+ICP static mode the map can be swapped at runtime; no restart. Put the
new `.yaml`+`.pgm` under `data/localization/` on the host (it is mounted
read-only at `/root/.ros` in the navigation container), then call map_server
from the robot (do not use `file://`, and call from Jazzy, not a Lyrical PC):

```bash
docker exec navbot-navigation bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
     "{map_url: \"/root/.ros/maps/floor1.yaml\"}"'
```

map_server republishes `/map` (transient-local), the global costmap static
layer resizes, and AMCL logs `Received a new map`. Then set the initial pose
(RViz **2D Pose Estimate** → `/initialpose`) to re-localize on the new map.

Prefer `POST /api/v1/maps/<name>/load`: it writes the `active_map.yaml` pointer
(so the choice survives restart) and, when static, hot-loads via `map_server`
(a couple of seconds, no nav2 restart). When nav is down or in exploration it
restarts static nav on the map. A raw `map_server/load_map` call above still
works but does not update the boot pointer.

## Making a new map (keyboard drive)

The `mapping` profile runs RTAB-Map SLAM + ICP (no AMCL/map_server). Stop only
the static `localization` backend so one odometry/map source runs; nav2 keeps
running on the live map.

```bash
cd ~/navbot_docker
docker compose stop localization

# Fresh graph for a NEW map (back up old DB + map first; files are root-owned).
cp data/localization/navbot_rtabmap.db  data/localization/navbot_rtabmap.db.bak
cp data/localization/navbot_map.pgm     data/localization/navbot_map.pgm.bak
cp data/localization/navbot_map.yaml    data/localization/navbot_map.yaml.bak
sudo rm -f data/localization/navbot_rtabmap.db   # omit to extend the old map

docker compose --profile mapping up -d mapping
```

Drive slowly with keyboard teleop (laptop or robot):
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Watch in RViz: Map `/map`, LaserScan `/scan`, TF; fixed frame `map`.

Save the map over the default name so static mode picks it up:
```bash
docker exec navbot-mapping bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/navbot_map'
```

Return to static navigation and make the saved map active:
```bash
docker compose stop mapping
curl -s -XPOST -d '{"name":"navbot_map"}' http://127.0.0.1:8091/maps/select
```
(The agent's **Stop & save** does this automatically for the session's map.)
Set the AMCL initial pose in RViz (2D Pose Estimate). To keep several maps, use
the agent's mapping start with a name (saved under `data/localization/maps/`)
and switch later with `POST /api/v1/maps/maps/<name>/load` — hot in static mode.

## Reloading config changes

`src/navbot_docker_bringup/{config,launch}` are bind-mounted over the image's
installed copies, so edits apply on a container restart (no rebuild):

```bash
# nav2 params / costmaps / controller
$EDITOR src/navbot_docker_bringup/config/nav2_params.yaml
docker compose restart navigation

# EKF
$EDITOR src/navbot_docker_bringup/config/ekf.yaml
docker compose restart localization        # or: docker compose restart mapping

# motor / Madgwick
$EDITOR src/navbot_docker_bringup/config/motor_params.yaml
docker compose restart bringup
```

Launch-file edits also apply on `docker compose restart <service>`. Compose
changes (commands/mounts) need `docker compose --profile nav up -d` or
`sudo systemctl restart navbot`. Node source changes (e.g. `navbot_goal_bridge`)
still need `docker compose build` + restart. `ros2 param set` works for a quick
single-parameter test but is lost on restart.

## AMCL initial pose after restart

AMCL is configured with `set_initial_pose: true` / `initial_pose (0,0,0)`, so
restarting the `navigation` container makes it believe the robot is at the map
origin — even if it has moved. Always re-seed after a navigation restart:

- RViz **2D Pose Estimate**, or publish `/initialpose`
  (`geometry_msgs/PoseWithCovarianceStamped`, frame `map`).
- Then verify `ros2 run tf2_ros tf2_echo map base_link`.

Waypoint accuracy at `xy_goal_tolerance: 0.10` is ~0.10 m. Tighter is limited by
the open-loop base: below ~0.1 m/s the wheel PWM command falls under the motor
deadband, so it stops creeping.

## Devices / udev

Installed once on the host by `scripts/install_udev.sh`:

| Symlink | Device |
|---|---|
| `/dev/mylidar` | LD06 (CP210x) |
| `/dev/myimu` | Yahboom IMU (CH340) |
| `/dev/ttyACM0` | STM32 CDC |

USB enumeration order can swap `ttyUSB0/1`; the vendor/product-based udev rules
keep the symlinks stable. If a device disappears, check `lsusb` and re-run the
udev script.

## Laptop RViz

```bash
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
rviz2
```
Add: Map `/map`, LaserScan `/scan`, TF; fixed frame `map`.

A laptop can *visualize* everything across distros (topics/TF/standard messages
are wire-compatible), but **nav2 action goals are not**: the robot is Jazzy
(nav2 1.3) while a Lyrical laptop has nav2_msgs 1.5, whose
`ComputePathToPose`/`NavigateToPose` layout differs (e.g. `viapoints`). Sending
a nav2 action goal from the laptop aborts with `TF_ERROR`.

Use RViz's **2D Goal Pose** tool instead: it publishes the standard
`/goal_pose` (`geometry_msgs/PoseStamped`), and the Jazzy-side
`goal_pose_bridge` turns that into a local `NavigateToPose` action. From a shell:
```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

If the robot topics never appear, the LAN/AP is probably dropping the DDS
multicast group (`239.255.0.1:7400`). Add the robot as a Fast DDS initial peer
on the laptop and point `FASTDDS_DEFAULT_PROFILES_FILE` at that XML. Use
`initialPeersList` locators for the robot's **current** address on the
deterministic RTPS ports `7410 + 2*participantId` (e.g. 7410-7450) so every
robot node is reached; allow ~20-30 s for the first discovery.

The robot gets its address over DHCP (it changed from `10.8.0.62` to
`10.8.0.65` after a power cycle). Reserve the address in pfSense/AdGuard, or
update the laptop's peer XML whenever the IP changes.

## Reboot behaviour

The stack starts automatically at boot via the `navbot.service` systemd unit
(`scripts/navbot.service`, installed once):

```bash
sudo cp scripts/navbot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now navbot.service
```

The Pi has no RTC, so the unit first waits (up to 60 s) for
`NTPSynchronized=yes` before starting containers, then waits for
`/dev/mylidar`, `/dev/myimu` and `/dev/ttyACM0` (up to 30 s). This prevents a
post-boot clock jump from leaving stale TF timestamps (`Extrapolation Error`,
AMCL dropping scans). It then runs `docker compose --profile nav up -d` as
`vrtb` (bringup + localization + navigation); `docker compose --profile nav
down` runs on stop. The services also carry `restart: unless-stopped`, so
Docker restarts them if the daemon comes
back without the unit.

```bash
systemctl status navbot            # unit state
journalctl -u navbot -b            # boot log
sudo systemctl restart navbot      # re-apply compose.yaml
```

To start manually (e.g. for debugging), first `sudo systemctl stop navbot` to
avoid the unit and your shell both driving the same project.

## Resource notes

- Image ~1.4 GB; measured on the Pi 5 with all services up: bringup ~15%,
  localization ~20%, navigation ~29% of one core (load ~1.2 on 4 cores).
- `ROS_LOG_DIR=/tmp/roslog` keeps logs ephemeral inside each container.
- `ipc: host` is required for Fast DDS shared-memory transport.
- Local planner is MPPI at `controller_frequency: 5.0`, holonomic/omni
  (`motion_model: Omni`, `model_dt: 0.2`, `time_steps: 15`,
  `batch_size: 4000`, `vx_min: 0.0`, `vx_max/vy_max/wz_max = 0.5/0.15/1.2`,
  TwirlingCritic, `PathAngleCritic` weight 5, forward preference, 0.5 rad threshold). MPPI requires
  `model_dt <= 1/controller_frequency`. The low lateral limit makes longer
  paths rotate to face the path rather than strafe sideways.
  Goal tolerance is `0.10/0.20`; progress radius 0.5. Costmaps use
  `robot_radius: 0.15` (30 cm diameter) and `inflation_radius: 0.30`: the
  center can approach ~0.30 m from walls (body edge ~0.15 m).
- `velocity_smoother` allows `[0.5, 0.15, 1.2]`; keep the y (strafe) limit
  non-zero, otherwise omni lateral motion is zeroed out.

## Low-speed buzz / minimum command

The STM32 base needs a fair amount of PWM to overcome stiction. Do **not** use
a body-velocity floor (`min_linear`/`min_angular`): it makes nav2 command a
fixed 0.5 m/s in whatever direction, which causes lurching/screensaver
strafing. They are currently 0. If the base stalls at low commands, use a
per-wheel floor instead:

```yaml
# motor_params.yaml
min_linear: 0.0
min_angular: 0.0
min_pwm: 0          # try 50-60 if the base stalls; keeps commanded direction
deadband: 0.02
wheel_deadband: 0.01
```

Tune with `docker compose restart bringup` (no rebuild; driver code supports
it).
