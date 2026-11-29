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

## Navigation modes

- **Static (current default)**: `localization` runs with `slam:=false` (ICP
  only); `navigation` runs `map_server` + `amcl` and loads
  `data/localization/navbot_map.yaml`. AMCL starts at map pose `(0,0,0)` and
  publishes `map→odom`; `/map` is the 98x74 pgm.
- **Odometry source**: `use_ekf:=false` (current) = lidar ICP only, publishing
  `/odom` + `odom→base_link`; `use_ekf:=true` = ICP + IMU via
  `robot_localization` (ICP publishes `/odom_icp`, EKF owns the TF).
- **SLAM**: `localization` runs with `slam:=true` (RTAB-Map owns `map→odom` and
  `/map`); start `navigation` with `static_map:=false` (no map_server/AMCL).

The launch args are set in `compose.yaml` / passed on the `ros2 launch` line.
Never run RTAB-Map and map_server/AMCL together, nor two odometry TF owners
(duplicate `/map`/`map→odom` or `odom→base_link`).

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

In static mode, `navbot_map.yaml` is what `map_server` loads on the next
restart; in SLAM mode nav2 consumes RTAB-Map's live `/map` instead.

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
This only lasts until restart: `map_server`'s startup `yaml_filename` (or the
`map_yaml` launch arg) still points at the old map.

## Making a new map (keyboard drive)

The `mapping` profile runs RTAB-Map SLAM + ICP (no AMCL/map_server). Stop the
normal localization/navigation first so only one odometry/map source runs.

```bash
cd ~/navbot_docker
docker compose stop localization navigation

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

Return to static navigation:
```bash
docker compose stop mapping
docker compose --profile nav up -d localization navigation
# or: sudo systemctl restart navbot
```
Set the AMCL initial pose in RViz (2D Pose Estimate). To keep several maps, save
under `data/localization/maps/<name>` and start navigation with
`map_yaml:=/root/.ros/maps/<name>.yaml` or use `/map_server/load_map`.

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
  `batch_size: 4000`, `vx_min: 0.0`, `vx_max/vy_max/wz_max = 0.5/0.5/0.9`,
  TwirlingCritic). MPPI requires `model_dt <= 1/controller_frequency`.
  Goal tolerance is `0.10/0.20`; progress radius 0.5. Costmaps use
  `robot_radius: 0.15` (30 cm diameter) and `inflation_radius: 0.30`: the
  center can approach ~0.30 m from walls (body edge ~0.15 m).
- `velocity_smoother` allows `[0.5, 0.5, 0.9]`; keep the y (strafe) limit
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
