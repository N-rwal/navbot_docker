# Troubleshooting

## 1. `./nb build` fails: `image "navbot:jazzy": already exists`

`build:` must be on one service only (`bringup`); other services reference
`image:`. Then `./nb build`.

## 2. `./nb up` hangs creating a container

- Corrupt image from a racing build (see 1): `docker rmi -f navbot:jazzy && ./nb build`.
- First unpack after a build is slow on eMMC/SD (containerd image store): let it
  finish; don't Ctrl-C.
- A killed `up`/`build` can linger and race a retry. Find and kill it by PID,
  then `sudo systemctl restart containerd docker`. Don't `pkill -f './nb up'`
  from a shell whose own command contains that literal.

## 3. `Package 'navbot_docker_bringup' not found`

Built with `colcon build --symlink-install` then `rm -rf build`. Use a plain
install and scan only `core/ros/src` + `platforms/navbot/ros/src`:

```dockerfile
RUN . /opt/ros/jazzy/setup.sh && colcon build --base-paths src && rm -rf build log
```

`--base-paths src` also avoids treating vendored `platforms/navbot/third_party/YbImuLib` as a
package.

## 4. Host/laptop cannot see topics

Expected: DDS is localhost-only on the robot (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`,
`ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=0`) so robots sharing a LAN cannot mix
`/tf`, `/scan` or `/map`. Use the HTTP API/UI from outside; for on-robot CLI use
`docker exec` inside a container with the same env (`rmw_fastrtps_cpp`).

## 5. Device paths missing

`/dev/mylidar` (CP210x `10c4:ea60`), `/dev/myimu` (CH340 `1a86:7523`),
`/dev/ttyACM0` (STM32). Check `lsusb`; re-run `platforms/navbot/scripts/install_udev.sh`. If they
were absent at container start, drivers fail to open and exit — plug them and
`./nb restart bringup`.

## 6. IMU "dead" at rest

Not a fault: the Yahboom gyro dead-bands at rest (0 below a small rate) and
reports real rates while moving. Accel is published in m/s².

## 7. ICP stuck / no `odom→base_link`, never localizes

If ICP started while the lidar was missing it can stay stuck with failed
registration (`No matches available`) and a drifted guess. Once `/scan` is valid,
`./nb restart localization` resets it (nav2 stays up).

## 8. RTAB-Map warnings

- `bag-of-words loop closure detection will be disabled` — expected for
  lidar-only.
- `Did not receive data since 5 seconds` — check `/scan` and `/odom` are up and
  the `scan` remap is correct (`subscribe_depth/rgb: false`).

## 9. nav2 down (`mode: unknown`, `nav2_active: null`)

Usually the static backend cannot load the map. In
`./nb logs localization` look for
`Failed to load map yaml file: /root/.ros/active_map.yaml`. `active_map.yaml` is
a pointer written by `navbot-moded`; if no map was ever selected, select one:

```bash
curl -s -XPOST -d '{"name":"maps/<name>"}' http://127.0.0.1:8091/maps/select
```

nav2 core runs continuously; mode/map switches only recreate `localization`. On a
fresh boot with no map, `navbot-moded` starts exploration (RTAB-Map).

## 10. `map mode helper unavailable (connection refused)`

The agent calls the host helper at `127.0.0.1:8091`. If it is missing/crashed:

```bash
systemctl status navbot-moded --no-pager
curl -s http://127.0.0.1:8091/healthz
journalctl -u navbot-moded -n 30 --no-pager
```

`PermissionError: .../data/localization/maps` means Docker created the data dir
root-owned; `chown -R <user>:<user> data/localization` then restart the helper.
