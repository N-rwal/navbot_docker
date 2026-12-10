# AGENTS.md

Operational notes for agent sessions working on **this** repo (navbot Docker
stack on the Raspberry Pi 5). Keep secrets out (repo is public).

## Host / repo

- Robot host: Raspberry Pi 5, Ubuntu 24.04 aarch64; user `vrtb` (sudo).
- Repo on the robot: `~/navbot_docker` (git, upstream
  `git@github.com:N-rwal/navbot_docker.git`, branch `main`).
- Validated native fallback stack lives outside this repo (a separate
  workspace); this repo is the containerized replacement.

## Stack shape

- One image `navbot:jazzy` (ROS 2 Jazzy base + RTAB-Map + imu-tools + nav2 +
  robot_localization). Compose services: `bringup`, `localization`,
  `navigation` (profile `nav`; started at boot by `navbot.service`), `agent`
  (profile `nav`; HTTP API on `:8080`, own image
  `navbot-agent:jazzy`), and `mapping` (profile `mapping`; manual RTAB-Map SLAM
  session, no restart).
- `src/navbot_docker_bringup/{config,launch}` are bind-mounted read-only over the
  installed image paths, so YAML/launch edits apply on
  `docker compose restart <service>` without a rebuild.
- `bringup`: LD06 (`/scan`), Yahboom IMU + Madgwick (`/imu/data`), STM32 motor
  (`/cmd_vel`), static `base_link→laser` and `base_link→imu_link`. Privileged +
  `/dev` bind mount.
- `localization`: the **location backend** + `rtabmap_odom/icp_odometry`.
  `use_ekf:=false` (current) = lidar-only: ICP publishes `/odom` +
  `odom→base_link`. `use_ekf:=true` feeds `/odom_icp` to
  `robot_localization/ekf_node` (+ `/imu/data`). Backend by `slam`:
  `slam:=false` runs `map_server` (loads the `active_map.yaml` pointer) +
  `amcl` (`/map`, `map→odom`); `slam:=true` runs `rtabmap` (SLAM; `/map`,
  `map→odom`).
- `navigation`: **nav2 core only, always on** (`static_map:=false`): MPPI
  controller (holonomic/omni, 5 Hz, 15 steps, 4k batch), NavFn planner,
  behaviors, BT navigator, velocity smoother, plus `goal_pose_bridge`
  (`/goal_pose` -> `/navigate_to_pose`). It consumes `/map` + `map→odom` from
  whatever backend `localization` provides, so switching static/exploration/
  mapping never restarts (or rebuilds) nav2.
- TF: `map → odom → base_link → laser/imu_link` (map→odom from AMCL in static,
  or RTAB-Map in exploration/mapping).
- Modes (all keep nav2 up; only the `localization`/`mapping` container swaps):
  static = `localization slam:=false` (map_server+AMCL); exploration =
  `slam:=true` (RTAB-Map); mapping = `--profile mapping` container. `navbot-moded`
  flips `NAVBOT_SLAM`/`NAVBOT_STATIC_MAP`/`NAVBOT_MAP_YAML`. Do not run two
  map/`map→odom` publishers or two odometry TF owners.
- Command chain: controller/behaviors -> `cmd_vel_nav` -> velocity_smoother ->
  `/cmd_vel` -> STM32 driver.
- `agent`: FastAPI + one rclpy node (`/status`, `/pose`, `/maps`, previews,
  `POST /goal`, `POST /cancel`, map load, mapping start/stop,
  `POST /exploration/start|stop`). Pose is composed from `/tf` so a UI can poll
  at 2 Hz; goals use the local `NavigateToPose` action and cancel also publishes
  a brief zero `/cmd_vel`. Map load **hot-loads** through `map_server` when the
  static backend is up (seconds, no nav2 restart); when it is not (exploration/
  down) `navbot-moded` swaps the localization backend back to static (nav2 core
  still not restarted). `mode=mapping` is driven by the helper's session marker
  in `data/localization/.navbot-session.json` (nav2 runs during mapping too).
  `docker/Dockerfile.agent` is `FROM navbot:jazzy` + pip FastAPI/uvicorn, so it
  does not need a colcon rebuild. No `docker.sock`; modes are inferred from ROS,
  not Docker. Auth is off unless `NAVBOT_API_TOKEN` is set in `.env`
  (gitignored); recommend enabling it now that `/goal` moves the robot. CORS
  origins come from `NAVBOT_API_CORS_ORIGINS` (a reverse proxy makes it
  unnecessary).
- `navbot-moded`: host systemd helper (`127.0.0.1:8091`, runs as `vrtb` with
  docker group). It owns allowlisted `docker compose` mode transitions the agent
  calls over localhost: mapping start/stop/save, static-map select/persist, and
  exploration start/stop. It also reconciles the boot mode (active map -> static,
  no map -> exploration) on a fresh boot only. Mode switches only recreate the
  light `localization` (or `mapping`) container; nav2 core is never restarted,
  and a mapping session keeps nav2 running. Active map is recorded in
  `data/localization/active_map` (name) and `active_map.yaml` (pointer to the
  selected map). Session state is `data/localization/.navbot-session.json` (the
  agent reads it for `mode=mapping`). The mapping
  container gets `NAVBOT_MAP_DB=/root/.ros/maps/<name>.db`; `navbot_map` uses
  `/root/.ros/navbot_rtabmap.db`.
- `network_mode: host`, `ipc: host`, DDS `ROS_DOMAIN_ID=0`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Common commands

```bash
cd ~/navbot_docker
docker compose --profile nav up -d               # all services
docker compose ps
docker compose logs -f --tail=50 localization
docker compose logs -f --tail=50 navigation
docker compose restart navigation                # reload nav2 YAML (mounted)
docker compose restart localization              # reload ekf.yaml / mode
docker compose build                             # only for node source/Dockerfile
docker compose build agent                       # after navbot:jazzy exists
docker compose --profile nav up -d agent         # HTTP API on :8080
docker compose logs -f agent
sudo systemctl status navbot-moded --no-pager    # host map helper
curl -s http://127.0.0.1:8091/healthz
sudo systemctl restart navbot                    # recreate containers via unit
docker compose --profile nav down

# mapping session (keyboard drive; keep nav2 running, swap only localization)
docker compose stop localization                   # stop the static/rtabmap backend
docker compose --profile mapping up -d mapping     # slam:=true, use_ekf:=false
# ... map_saver_cli -f /root/.ros/navbot_map ...
docker compose stop mapping
curl -s -XPOST -d '{"name":"navbot_map"}' http://127.0.0.1:8091/maps/select

# modes via the helper (the agent proxies these on /api/v1)
curl -s -XPOST -d '{"name":"maps/layer1"}' http://127.0.0.1:8091/maps/select
curl -s -XPOST http://127.0.0.1:8091/exploration/start
curl -s -XPOST http://127.0.0.1:8091/exploration/stop
```

Boot unit: `navbot.service` runs `docker compose --profile nav up -d` and waits
for the serial devices. After a rebuild use `sudo systemctl restart navbot`.

Laptop RViz: `export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.

## Devices

`/dev/mylidar` (LD06, CP210x 10c4:ea60), `/dev/myimu` (Yahboom, CH340
1a86:7523), `/dev/ttyACM0` (STM32). Installed by `scripts/install_udev.sh`.

## Gotchas (see docs/TROUBLESHOOTING.md)

- Build only on the `bringup` service (one image tag) or the build collides.
- Dockerfile: plain `colcon build --base-paths src`; never `--symlink-install`
  together with `rm -rf build`.
- Don't Ctrl-C a first `docker run`/`build` mid-unpack (containerd image store,
  slow SD card); a corrupted image needs `docker rmi -f navbot:jazzy` + rebuild.
- Avoid `pkill -f 'docker compose up'` in a shell containing that literal (it
  can kill itself). Kill by PID; restart `containerd`/`docker` to clear phantoms.
- The Yahboom gyro dead-bands at rest (0) and works while moving; accel is
  published in m/s^2.
- `localization.launch.py` no longer passes `-d`: in SLAM mode the saved DB is
  reloaded and extended. A *new* map needs
  `sudo rm -f data/localization/navbot_rtabmap.db` (back up the old one first);
  files there are root-owned.
- Mapping profile: stop only `localization` (single odometry source), then
  `--profile mapping up -d mapping`; nav2 keeps running on the live map. Save
  with `map_saver_cli`. Never run `mapping` next to the static `localization`
  backend (dual map/odom).
- `map_server`+AMCL run in the **localization** container (static backend), not
  in `navigation`; both mount `./data/localization` (navigation ro). nav2 core
  consumes `/map` + `map→odom`, so mode switches never restart nav2. Map
  switching while static hot-loads via `map_server/load_map` (seconds); from
  exploration/down it recreates only `localization`. AMCL starts at map pose
  `(0,0,0)`; re-seed with **Set pose** if the robot looks misplaced.
- TF ownership follows `use_ekf`: `true` -> EKF owns `odom→base_link` and ICP
  publishes `/odom_icp` with `publish_tf=False`; `false` -> ICP publishes
  `/odom` and owns the TF. Never run both at once.
- `compose.yaml` currently pins `use_ekf:=false` (lidar-only) for IMU-fusion
  debugging; flip it back to `true` to re-enable the EKF.
- `/amcl_pose` is latched (RELIABLE + TRANSIENT_LOCAL). The agent must subscribe
  with matching durability and compute pose age from the header stamp, otherwise
  a stale pose looks fresh on startup.
- AMCL only runs an update (and republishes `/amcl_pose`) after `update_min_d` /
  `update_min_a`, so pose age grows on a stationary robot. The agent derives
  `localized` from fresh `map→odom` TF, not from `/amcl_pose` age.
- `ros2 node list` is flaky on this Pi (Wi-Fi/Fast DDS); prefer topic/service
  checks. The agent uses `/map` publisher info + the read-only
  `/lifecycle_manager_navigation/is_active` Trigger instead.
- Agent resource use with TF pose + 2 Hz UI polling: ~7-8% of one core, ~75 MB
  RSS (`docker stats`; exec'd `ros2` CLI probes count against the container).
- `goal_pose_bridge` maps `/goal_pose` -> `NavigateToPose`. Jazzy's action goal
  field is `goal.pose` (not `goal.goal`). Use RViz "2D Goal Pose", not the nav2
  panel, from a non-Jazzy PC.
- The agent owns its own `NavigateToPose` client (not the bridge). It rejects a
  new goal while one is queued/active; cancel first. There is still no
  `twist_mux`, so treat `/goal` as supervised motion.
- New maps stay in their SLAM frame (no coordinate anchoring/rotation). Nav2
  requires a zero map origin yaw; anchored maps with a non-zero yaw break the
  costmap and AMCL. Use **Set pose** after loading a new map. The UI draws maps
  exactly as stored and transforms markers/clicks through the origin.
- Map files are under `data/localization`; new maps under `maps/`. A map is
  `expandable` only if its RTAB-Map DB exists (`navbot_map` ->
  `navbot_rtabmap.db`, others -> `maps/<name>.db`). Stop & save runs
  `map_saver_cli` (retries with a 20 s subscription timeout), stops the
  `mapping` profile, marks the saved map active, and restarts the static
  `localization` backend on it (nav2 keeps running); re-seed AMCL with **Set
  pose** afterwards.
- Live mapping is available at `GET /api/v1/map/live.png` (agent renders the
  current OccupancyGrid). The UI shows it during `mode=mapping`; RViz is optional.
- nav2 now runs during mapping too, so `mode` is `navigation` unless the agent
  sees `data/localization/.navbot-session.json` (mapping) - then it reports
  `mode=mapping` and rejects goals. `/map` publisher info lingers in DDS, so it
  is only a secondary signal.
- AMCL's `initialpose` validator rejects quaternions whose norm differs from 1
  by >=1e-4. If publishing manually, compute `z=sin(yaw/2), w=cos(yaw/2)` with
  full precision (rounded values can be "malformed").
- nav2 and teleop both publish `/cmd_vel`; no `twist_mux` yet.
- `velocity_smoother` now allows `[0.5, 0.15, 1.2]`; the low lateral limit and
  MPPI `PathAngleCritic` forward preference / stronger weights
  make longer paths face the path instead of strafing the whole way.
- MPPI is sensitive to sample count/horizon: 1k samples + 40 steps + tight
  goals produced erratic strafing. Config now follows the nav2 omni example
  (5 Hz, `model_dt 0.2`, `time_steps 15`, `batch_size 4000`, goal `0.10/0.20`,
  `vx_min 0`, TwirlingCritic). 10k samples is too heavy for the Pi 5.
- Driver body minimums are off (they caused lurching). Use per-wheel `min_pwm`
  (50-60) only if the open-loop base stalls at low commands; tune in
  `motor_params.yaml` + `restart bringup`.
- Waypoint accuracy measured ~0.10 m at `xy_goal_tolerance: 0.10` (0.5 m goal
  to `(-0.045,-0.127)`, 0.108 m short). Tighter is limited by the base stopping
  below ~0.1 m/s. Goal is `0.10/0.20`.
- Restarting the `localization` container (static backend) resets AMCL to
  `initial_pose` (0,0). Re-seed via `/initialpose`/RViz after a static-backend
  restart or map change, or nav2 will drive to the wrong place.
- The Pi has no RTC: `navbot.service` waits for `NTPSynchronized=yes` before
  starting. If containers start before NTP, the clock jump leaves stale TF
  (AMCL drops scans, nav2 throws `Extrapolation Error`); restart the unit once
  the clock is correct.
- The robot IP is DHCP and can change across power cycles (seen `.62` -> `.65`).
  The laptop's Fast DDS `initialPeersList` hardcodes it; reserve it in DHCP or
  update `~/.config/ros2/fastdds_initial_peers.xml` and restart the ros2 daemon.

## Next steps

- Tune MPPI speeds / velocity_smoother limits; costmaps use robot_radius
  0.15 (30 cm diameter) and inflation 0.30 (center approaches ~0.30 m from
  walls; 0.8 m gaps are comfortable).
- Add map-select and exploration (`/exploration/start|stop`) controls to the
  navui GUI (API already exists).
- Add `twist_mux` to arbitrate teleop vs nav2.
- Validate path-facing on longer real trajectories; increase `vy_max` only if
  tight-space strafing needs it.
- Consider a USB SSD for Docker data-root (SD card is the bottleneck).
