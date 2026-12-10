# Troubleshooting

Hard-won issues from bringing this up on a Raspberry Pi 5 (Ubuntu 24.04).

## 1. `docker compose build` fails with `image "navbot:jazzy": already exists`

Cause: `build:` was attached to multiple services sharing one image tag, so
Compose built the same tag concurrently and one export collided.

Fix: attach `build:` to **one** service only (`bringup`); other services just
reference `image:`. Then `docker compose build`.

## 2. `docker run` / `docker compose up` hangs creating a container

Symptoms: no containers listed, load spikes, several `unpigz -d -c` processes
under containerd; or a "container name already in use" error for a container
`docker ps -a` cannot see.

Causes / fixes:
- **Corrupt image from a racing build** (see #1): rebuild cleanly.
  `docker rmi -f navbot:jazzy && docker compose build`.
- **Containerd image store unpacking on a slow SD card**: the first run after a
  build unpacks layer tarballs (can take ~1-2 min). Let it finish; don't Ctrl-C.
- **Killed `up`/`build` left a linger process**: a timed-out SSH command can
  leave `docker compose up` running, which then races the retry and produces
  phantom name conflicts. Find and kill it by PID, then restart the runtime:
  ```bash
  ps -eo pid,etime,cmd | grep -E '[d]ocker[ -]compose'
  kill -9 <pids>
  sudo systemctl restart containerd docker
  ```
  Note: don't `pkill -f 'docker compose up'` in a shell whose own command line
  also contains that literal — it matches and kills itself. Use explicit PIDs or
  bracketed patterns (`'docker compose u[p]'`) in a *separate* command.

## 3. Container workspace broken: `Package 'navbot_docker_bringup' not found`

Cause: built with `colcon build --symlink-install` and then `rm -rf build`, which
invalidates the develop-mode hooks in `install/setup.bash`.

Fix: in the Dockerfile use a plain install and scan only `src/`:
```dockerfile
RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --base-paths src && \
    rm -rf build log
```
`--base-paths src` also prevents `colcon` from treating the vendored
`third_party/YbImuLib` (bare `setup.py`) as a package.

## 4. Host/laptop cannot see container topics

Symptom: inter-container DDS works (icp consumes `/scan`), but `ros2 topic list`
on the host shows nothing/partial.

Cause: DDS discovery range over Wi-Fi.

Fix: `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` for every participant (it is set in
`compose.yaml`; export it on the laptop too), same `ROS_DOMAIN_ID` (0), same
`RMW_IMPLEMENTATION` (`rmw_fastrtps_cpp`).

## 5. Device paths

- `/dev/mylidar` → CP210x (`10c4:ea60`), `/dev/myimu` → CH340 (`1a86:7523`),
  `/dev/ttyACM0` → STM32.
- USB enumeration order may swap `ttyUSB*`; the udev rules key on USB
  vendor/product, so symlinks stay correct. Re-run `scripts/install_udev.sh`.

## 6. IMU looks "dead" (gyro all zeros)

Not a fault: the Yahboom gyro **dead-bands at rest** (reads 0 below a small rate)
and reports real rates while moving. Verified: 0 at rest, up to ~0.8 rad/s during
a rotation. The driver also publishes acceleration in **m/s^2** (the vendor lib
returns g; the driver converts).

## 7. RTAB-Map warnings

- `bag-of-words loop closure detection will be disabled` — expected for
  lidar-only (no camera). Loop closure uses scan/space proximity with ICP.
- `Did not receive data since 5 seconds` — check `/scan` and `/odom` are both up
  and that the `scan` remap is correct; ensure `subscribe_depth/rgb: false`.

## 8. nav2 stays down (`mode: unknown`, `nav2_active: null`)

Usually `map_server` cannot load the boot map. In
`docker compose logs navigation` look for
`Failed to load map yaml file: /root/.ros/active_map.yaml` (or a missing map).

- `active_map.yaml` is a pointer the host helper writes; if no map was ever
  selected it may be missing. Select one:
  ```bash
  curl -s -XPOST -d '{"name":"maps/<name>"}' http://127.0.0.1:8091/maps/select
  # or: POST /api/v1/maps/maps/<name>/load   (works even when nav2 is down)
  ```
- On a fresh boot with **no** map, `navbot-moded` starts **exploration**
  (RTAB-Map + nav2) instead. Selecting a map from exploration restarts nav2
  (~40-60 s on the Pi/eMMC); switching maps while already static is a hot load
  (seconds) and does not restart nav2.

## 9. `map mode helper unavailable (connection refused)`

The agent reaches the host helper at `127.0.0.1:8091`, so mapping/map-select
fails if `navbot-moded` is not installed/running:

```bash
systemctl status navbot-moded --no-pager
curl -s http://127.0.0.1:8091/healthz
journalctl -u navbot-moded -n 30 --no-pager
```

If it crashes with `PermissionError: .../data/localization/maps`, Docker
created `data/localization` root-owned. Fix ownership so the helper (docker
group user) can manage maps, then restart it:
```bash
sudo chown -R <user>:<user> data/localization
sudo systemctl restart navbot-moded
```

## 10. Behavior notes carried over from the native setup

- The old RF2O + EKF chain produced translation rotated relative to physical
  motion (RF2O ignores `scan.angle_min` and assumes index N/2 = forward). It was
  replaced by RTAB-Map + ICP; do not resurrect RF2O for this robot.
- `slam_toolbox` alone does not localize without a moving odometry source;
  that's why RTAB-Map (`icp_odometry`) is used here.
