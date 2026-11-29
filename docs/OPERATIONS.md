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
`initialPeersList` locators for `10.8.0.62` on the deterministic RTPS ports
`7410 + 2*participantId` (e.g. 7410-7450) so every robot node is reached;
allow ~20-30 s for the first discovery.

## Reboot behaviour

The stack starts automatically at boot via the `navbot.service` systemd unit
(`scripts/navbot.service`, installed once):

```bash
sudo cp scripts/navbot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now navbot.service
```

It waits for `/dev/mylidar`, `/dev/myimu` and `/dev/ttyACM0` (up to 30 s), then
runs `docker compose --profile nav up -d` as `vrtb` (bringup + localization +
navigation); `docker compose --profile nav down` runs on stop. The services also
carry `restart: unless-stopped`, so Docker restarts them if the daemon comes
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
- Local planner is DWB at `controller_frequency: 4.0`, holonomic/omni
  (`max_vel_y: 0.15`, strafing enabled). Costmaps use `robot_radius: 0.30` and
  `inflation_radius: 0.40` so an 0.8 m gap centerline is free.
