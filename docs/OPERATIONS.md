# Operations

## Daily start/stop

```bash
cd navbot_docker
docker compose up -d bringup localization
docker compose ps
docker compose logs -f --tail=50 localization
docker compose down
```

Individual service:
```bash
docker compose restart localization
docker compose logs -f bringup
```

## Build / update workflow

The ROS workspace is baked into the image (`navbot:jazzy`). After changing
anything under `src/` or `docker/Dockerfile`:

```bash
docker compose build          # builds once, on the bringup service
docker compose up -d          # recreates containers with the new image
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
ros2 topic list | grep -E '^/(scan|odom|map)$'
ros2 topic hz /scan          # ~10 Hz
ros2 topic hz /odom          # ~10 Hz (ICP)
ros2 topic echo /map --once --field info   # growing width/height
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
```

Inside a container:
```bash
docker exec -it navbot-localization bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
ros2 node list
```

## Data persistence

RTAB-Map's database is written to `./data/localization` on the host (mounted at
`/root/.ros`). The localization launch passes `-d`, so a **new map is created on
each start**. To keep maps across restarts, remove `arguments=['-d']` from
`src/navbot_docker_bringup/launch/localization.launch.py`.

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

## Reboot behaviour

Containers do not start automatically after reboot. Either start them manually
or add a systemd unit that runs `docker compose up -d` in `navbot_docker` (not
included here; add deliberately).

## Resource notes

- Image ~1.4 GB; container RSS modest (ICP ~5 ms/scan on the Pi 5).
- `ROS_LOG_DIR=/tmp/roslog` keeps logs ephemeral inside each container.
- `ipc: host` is required for Fast DDS shared-memory transport.
