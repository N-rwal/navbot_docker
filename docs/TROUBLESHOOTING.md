# Troubleshooting — Lite3

## Build

- `docker compose build` looks idle (low CPU) for minutes: it is `apt`
  downloading ROS packages (PCL/RTAB-Map make this a few hundred MB). Check
  progress with `docker compose build bringup` output, not CPU.
- `image "lite3:jazzy": already exists`: `docker rmi -f lite3:jazzy` then
  rebuild.
- `Package 'navbot_docker_bringup' not found` inside a container: the image
  build did not finish; rebuild, or check that `/ws/install` is sourced by the
  entrypoint.

## Bringup / link

- No `/scan`: lidar is not a ttyUSB or wrong port. `ls -l /dev/mylidar`,
  `dmesg | tail`, then set `LITE3_LIDAR_PORT`. Check VID:PID against
  `scripts/udev/lidar.rules`.
- No `/leg_odom2`, `/imu/data`: UDP link down. Confirm host networking,
  `LITE3_MOTION_IP` (motion host), and that `heartbeat` is running
  (`ros2 node list | grep heartbeat`).
- `/cmd_vel` published but robot does not move: motion host not in nav/auto
  mode or not standing. Check `nav_mode` ran (`docker compose logs bringup`);
  re-publish nav-mode/get-up.

## Localization / nav2

- TF: no `odom→base_link`: EKF or ICP failed. With `use_ekf:=true`,
  `icp_odometry` must be publishing `/odom_icp` and `/imu/data` must arrive.
- AMCL pose jumps: LiDAR-only odometry drifts at speed; reduce velocity or
  switch to leg odometry once covariance is set.
- `planner_server`/`controller_server` inactive: check
  `ros2 lifecycle get`, and that `map→odom` exists (AMCL active or RTAB-Map
  running).

## Nav2 footprint/velocity

The default footprint is 0.60 x 0.40 m with `vx_max: 0.5`. If the robot clips
obstacles, raise `inflation_radius` (currently 0.45) or the footprint; if nav2
refuses narrow gaps, lower it. Tune in `config/nav2_params.yaml` and
`docker compose restart navigation`.

## Agent / maps

- Goal rejected "navigation mode is required": mapping session active or nav2
  not active; check `curl http://127.0.0.1:8080/api/v1/status`.
- `map_server load_map` fails: `active_map.yaml` points at a missing image
  (`image:` must be the container path `/root/.ros/...`).
