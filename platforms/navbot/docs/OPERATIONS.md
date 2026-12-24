# Operations

## Start / stop / logs

```bash
cd ~/navbot_docker
./nb --profile nav up -d
./nb ps
./nb logs -f --tail=50 localization
./nb logs -f --tail=50 navigation
./nb logs -f bringup
./nb --profile nav down
```

At boot `navbot.service` runs `./nb --profile nav up -d` (waiting for
NTP and serial devices first). `navbot-arm.service` runs `./nb
--profile arm up -d arm` only when `/dev/openmanipulator` exists; otherwise it
logs a skip and exits 0, so a disconnected arm does not crash-loop. Install/enable
both units from `platforms/navbot/scripts/` (adjust `User`/paths for the robot user):

```bash
sudo cp platforms/navbot/scripts/navbot.service platforms/navbot/scripts/navbot-moded.service \
        platforms/navbot/scripts/navbot-arm.service /etc/systemd/system/
# on radxa replace vrtb -> radxa and /home/vrtb -> /home/radxa in all three
sudo sed -i 's/User=vrtb/User=radxa/; s/Group=vrtb/Group=radxa/; s#/home/vrtb#/home/radxa#g' \
  /etc/systemd/system/navbot.service /etc/systemd/system/navbot-moded.service \
  /etc/systemd/system/navbot-arm.service
sudo systemctl daemon-reload
sudo systemctl enable navbot.service navbot-moded.service navbot-arm.service
```

## Build / update

```bash
./nb build            # ROS workspace image (bringup)
./nb build agent      # agent image (needs navbot:jazzy)
sudo systemctl restart navbot
```

Changing only `compose.yaml` / config / launch does not need a rebuild:
`./nb --profile nav up -d` recreates as needed. `config/` and `launch/`
are bind-mounted, so edits apply on `./nb restart <service>`. The
first unpack after a build can take a while on slow storage — let it finish.

## Auth

`agent` auth is disabled when `NAVBOT_API_TOKEN`, `NAVBOT_API_USER` and
`NAVBOT_API_PASSWORD` are all empty. Set a token (Bearer) and/or user+password
(HTTP Basic) in `.env`; if both are configured either works. `/healthz` is
always open. The navui nginx proxy adds the Basic `Authorization` header
server-side so browsers/headsets do not need the credential; if you change the
password, update that header in `/etc/nginx/sites-available/navui` on the navui
CT and reload nginx. After editing `.env`:
`./nb --profile nav up -d agent`. For a browser/WebXR client calling
the agent from another origin, set `NAVBOT_API_CORS_ORIGINS` (comma-separated).

## Teleop and arm API

`POST /api/v1/teleop` takes `{vx, vy, wz, ttl_ms}` (clamped to
`NAVBOT_TELEOP_MAX_*`), accepted only when ROS is up and no goal/mission is
active; the agent republishes `/cmd_vel` at 20 Hz and zeroes it after the TTL.
`POST /api/v1/teleop/stop` (and `/cancel`/`/stop`) zeroes and clears teleop.
Status includes `teleop`, `velocity` (odom twist) and `arm`. Full endpoint
reference: `docs/API.md`.

`GET /api/v1/arm` reports availability, joints, soft limits and gripper state.
`POST /api/v1/arm/joints` takes `{positions:[j1,j2,j3,j4]}` (radians) and
publishes a one-point `JointTrajectory` on `/arm_controller/joint_trajectory`
(streaming-friendly for VR); `POST /api/v1/arm/gripper` takes
`{position, max_effort}` and uses the `GripperCommand` action. Arm endpoints
return 503 when `navbot-arm` is not running.

## Verify

```bash
ros2 topic hz /scan                  # ~10 Hz
ros2 topic hz /odom                  # ~10 Hz
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map base_link
curl -s http://127.0.0.1:8080/api/v1/status | python3 -m json.tool
```

`./nb logs navigation` ends with `Managed nodes are active`. If devices
were missing at container start, plug them and `./nb restart bringup`
then `./nb restart localization` (ICP can stay stuck otherwise).

## Modes and map management

nav2 core (`navigation`) always runs (`static_map:=false`) and consumes `/map` +
`map→odom` from `localization`. Mode/map switches recreate only `localization`
(or the `mapping` container), never nav2.

- **Static** (`slam:=false`): `localization` runs ICP + `map_server` + AMCL,
  loading `data/localization/active_map.yaml` (the selected map pointer).
- **Exploration** (`slam:=true`): RTAB-Map owns `/map` + `map→odom`.
- **Mapping**: the `mapping` profile container runs RTAB-Map; nav2 keeps running.

`navbot-moded` writes the active map to `data/localization/active_map` (name)
and `active_map.yaml` (pointer to the selected map) and reconciles the boot mode
on a fresh boot: active map → static, no map → exploration.

```bash
# select a saved map (hot-loads via map_server when static; else swaps backend)
curl -s -XPOST -d '{"name":"maps/layer1"}' http://127.0.0.1:8091/maps/select

# exploration
curl -s -XPOST http://127.0.0.1:8091/exploration/start
curl -s -XPOST http://127.0.0.1:8091/exploration/stop

# mapping (via agent)
curl -s -XPOST -H 'Content-Type: application/json' \
  -d '{"name":"kitchen","expand":false}' http://127.0.0.1:8080/api/v1/mapping/start
# drive with teleop, then:
curl -s -XPOST -H 'Content-Type: application/json' \
  -d '{}' http://127.0.0.1:8080/api/v1/mapping/stop
```

Map files live in `data/localization/` (new maps under `maps/`); each map has
YAML/PGM and an RTAB-Map DB. `GET /api/v1/maps` reports `db`/`expandable`. New
maps stay in their SLAM frame; Nav2/AMCL assume zero origin yaw — use **Set
pose** after loading or switching maps. `Stop & save` retries `map_saver_cli`
(20 s timeout), marks the saved map active, and restores the static backend.
Mapping session state is `data/localization/.navbot-session.json`.

Install the helper once (adjust `User`/paths in the unit for the robot user):

```bash
sudo cp platforms/navbot/scripts/navbot-moded.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now navbot-moded
```

## Manual mapping (CLI, keyboard drive)

```bash
./nb stop localization                  # nav2 keeps running
cp data/localization/navbot_rtabmap.db data/localization/navbot_rtabmap.db.bak
sudo rm -f data/localization/navbot_rtabmap.db    # fresh DB for a new map
./nb --profile mapping up -d mapping
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# save (run in the container publishing /map):
docker exec navbot-mapping bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 run nav2_map_server map_saver_cli -f /root/.ros/maps/<name>'
./nb stop mapping
curl -s -XPOST -d '{"name":"maps/<name>"}' http://127.0.0.1:8091/maps/select
```

## Save / switch maps live

Prefer `POST /api/v1/maps/{name}/load`: it writes the active pointer and
hot-loads in static mode (seconds). A raw service call works for a quick test but
does not persist:

```bash
docker exec navbot-navigation bash -lc \
  'source /opt/ros/jazzy/setup.bash && \
   ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
     "{map_url: \"/root/.ros/maps/<name>.yaml\"}"'
```

After a map change, set the initial pose (**Set pose** / `/initialpose`).

## Missions

Missions are bound to a saved map and stored under `data/localization/missions/`.
They are managed in the **Missions** drawer of the UI (Select/Edit/Execute/Delete,
click the map to add waypoints, left-drag a waypoint to move it, middle-drag it
to rotate), or over the agent API. While a mission runs, Pause/Resume/Cancel and
Loop are in the map window (the loop button toggles repeating from waypoint 1).

```bash
# read / create or replace (one or more {x,y,yaw} in the map frame)
curl -s http://127.0.0.1:8080/api/v1/missions
curl -s -XPUT -H 'Content-Type: application/json' \
  -d '{"map":"maps/layer1","waypoints":[{"x":0.0,"y":0.0,"yaw":0.0},{"x":1.0,"y":0.5,"yaw":1.57}]}' \
  http://127.0.0.1:8080/api/v1/missions/patrol
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/patrol/execute
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/patrol/pause
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/patrol/resume
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/patrol/loop
curl -s -XPOST http://127.0.0.1:8080/api/v1/missions/patrol/cancel
curl -s -XDELETE http://127.0.0.1:8080/api/v1/missions/patrol
```

Execution requires navigation mode, active nav2, a localized robot, the
mission's map active, and no other goal/mission. Maps referenced by a mission
cannot be deleted until the mission is removed.

## Initial pose / AMCL

AMCL starts at map origin `(0,0,0)` (`set_initial_pose: true`). Restarting the
static `localization` backend resets it there; re-seed via **Set pose** or
`/initialpose` before sending goals.

## Reloading config

```bash
$EDITOR platforms/navbot/ros/src/navbot_docker_bringup/config/nav2_params.yaml && ./nb restart navigation
$EDITOR platforms/navbot/ros/src/navbot_docker_bringup/config/ekf.yaml        && ./nb restart localization
$EDITOR platforms/navbot/ros/src/navbot_docker_bringup/config/motor_params.yaml && ./nb restart bringup
```

Compose changes need `./nb --profile nav up -d` (or
`sudo systemctl restart navbot`). Source changes need a build.

## HTTP agent

`:8080`, FastAPI + one rclpy node; no rosbridge, no Docker socket. Endpoints are
listed in README.md; `/docs` serves the OpenAPI schema. Auth is off unless
`NAVBOT_API_TOKEN` is set in `.env`; `NAVBOT_API_CORS_ORIGINS` covers direct
browser calls.

## Devices / udev

| Symlink | Device |
|---|---|
| `/dev/mylidar` | LD06 (CP210x) |
| `/dev/myimu` | IMU (CH340) |
| `/dev/ttyACM0` | STM32 CDC |

Install once with `./platforms/navbot/scripts/install_udev.sh`. USB order can swap `ttyUSB*`; the
rules key on vendor/product.

## Local RViz / CLI

DDS is localhost-only per robot (`ROS_DOMAIN_ID=0`,
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`); access
from outside goes through the HTTP API/UI. For RViz/CLI on the robot:

```bash
docker exec -it navbot-bringup bash -lc \
  "source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOCALHOST_ONLY=1 && rviz2"
```

Fixed frame `map`; add Map `/map`, LaserScan `/scan`, TF. For goals from a
non-Jazzy PC use RViz **2D Goal Pose** (`/goal_pose` → `goal_pose_bridge`), not
the nav2 panel. If the laptop uses a Fast DDS initial-peer profile, update the
robot's current IP (DHCP) and restart the `ros2` daemon.

## Boot unit

`platforms/navbot/scripts/navbot.service` runs `./nb --profile nav up -d`, waiting up to
60 s for `NTPSynchronized=yes` and up to 30 s for the serial symlinks first. It
defaults to user `vrtb`; adjust for the robot user.

```bash
sudo cp platforms/navbot/scripts/navbot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now navbot.service
systemctl status navbot
journalctl -u navbot -b
sudo systemctl restart navbot
```

Stop the unit before starting the stack manually in a shell.
