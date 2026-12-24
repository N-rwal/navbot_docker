# navbot_docker

ROS 2 Jazzy navigation stack for the navbot base and its side projects. The
repository is organised as a **shared core** plus **per-platform overlays**:

| Platform | Hardware / stack | Image | Docs |
|---|---|---|---|
| `navbot` | Wheeled/omni base: STM32, Yahboom IMU, LD06, optional OpenManipulator-X arm + teleop API | `navbot:jazzy` | [`platforms/navbot/README.md`](platforms/navbot/README.md) |
| `drone` | LiDAR drone: Raspberry Pi 5, Matek H743-SLIM V3, ArduPilot DDS / micro-ROS, RPLIDAR S3 | `drone:jazzy` | [`platforms/drone/README.md`](platforms/drone/README.md) |
| `lite3` | Deeplab Lite3: Jetson, UDP motion host, RPLIDAR S3, `transfer` | `lite3:jazzy` | [`platforms/lite3/README.md`](platforms/lite3/README.md) |

Each platform builds its **own image and Compose stack** from only `core/` plus
its own `platforms/<p>/` directory; nothing from another platform is copied into
the image or started.

## Layout

```
compose.yaml                 shared base services (bringup, localization, mapping, navigation, agent)
nb                           platform-aware docker compose wrapper
core/
  agent/navbot_agent/        FastAPI + rclpy agent (maps, missions, auth, system, status)
  agent/tests/               agent unit tests
  docker/Dockerfile.agent    shared agent image (ARG BASE_IMAGE)
  docker/entrypoint.sh       shared ROS container entrypoint
  ros/src/navbot_goal_bridge shared ROS package
  scripts/navbot-moded.py    host map/mode helper (uses ./nb)
  docs/API.md                shared HTTP API reference
platforms/<platform>/
  platform.env               image/project/restart defaults for ./nb
  compose.override.yaml      platform services/mounts/launch args/env
  docker/                     platform Dockerfile(s)
  ros/src/                    platform ROS packages + node configs/launch files
  scripts/                    systemd units, udev rules + install script
  docs/                       platform notes (operations, troubleshooting, ...)
  .env.example                platform env template
  agent-ext/                  (navbot) optional agent extension mounted into agent
```

Runtime data (`data/localization`, maps, missions) stays at the repo root and
is shared by the active platform's containers.

## Platform selection (`./nb`)

The wrapper resolves the platform from `$NAVBOT_PLATFORM`, else `./.platform`
(untracked, one line):

```bash
echo navbot > .platform        # or drone / lite3; NAVBOT_PLATFORM overrides
./nb --profile nav up -d
./nb ps
./nb logs -f --tail=80 localization
./nb build                      # platform ROS image (image name from platform.env)
./nb build agent                # shared agent image (BASE_IMAGE = platform image)
./nb restart localization
./nb --profile mapping up -d mapping
./nb --profile arm up -d arm    # navbot only
```

`./nb` loads `platforms/<p>/platform.env` defaults and runs:

```bash
docker compose -p <project> \
  -f compose.yaml -f platforms/<p>/compose.override.yaml [--env-file .env] "$@"
```

Copy `platforms/<p>/.env.example` to `.env` at the repo root (untracked) for
secrets overrides.

## Getting the code

```bash
git clone --recurse-submodules git@github.com:N-rwal/navbot_docker.git
# or, in an existing checkout:
git submodule update --init --recursive
# only your platform's submodule:
git submodule update --init platforms/navbot/ros/src/ld06          # navbot LD06
git submodule update --init platforms/drone/ros/src/ld06          # drone old LD06 (unused)
git submodule update --init platforms/drone/ros/src/sllidar_ros2  # drone RPLIDAR S3
git submodule update --init platforms/lite3/ros/src/sllidar_ros2  # lite3 RPLIDAR S3
```

Submodules: `platforms/navbot/ros/src/ld06` and `platforms/drone/ros/src/ld06`
(both → `N-rwal/ld06`; drone's is kept but disabled in the image) plus
`platforms/drone/ros/src/sllidar_ros2` and `platforms/lite3/ros/src/sllidar_ros2`
(→ `N-rwal/sllidar_ros2`).

## Change workflow

| Change | Edit | Deploy on robot |
|---|---|---|
| Shared API/agent (status, missions, auth, maps) | `core/agent/...` | `git pull && ./nb build agent && ./nb --profile nav up -d agent` (no colcon rebuild) |
| Shared host helper (map/mode transitions) | `core/scripts/navbot-moded.py` | `git pull && sudo systemctl restart navbot-moded` |
| Shared ROS package / base Compose | `core/ros/...`, `compose.yaml` | `git pull && ./nb build && ./nb --profile nav up -d` |
| Platform config/launch (nav2 params, EKF, bringup args) | `platforms/<p>/ros/src/...` | `git pull && ./nb restart <service>` (bind-mounted) |
| Platform ROS package / Dockerfile / udev / systemd | `platforms/<p>/...` | rebuild image / reinstall unit on that robot |
| Platform-only agent feature (navbot arm/teleop) | `platforms/navbot/agent-ext/...` | `git pull && ./nb restart agent` (mounted read-only) |

`main` is the single development branch for all platforms; old
`drone`/`lite3` branches are archived (see tags `archive/pre-restructure-*`).

## Migrating an existing robot checkout

```bash
git pull --ff-only
echo <platform> > .platform
# reinstall the platform units (adjust paths if the checkout location changed)
sudo cp platforms/<platform>/scripts/navbot*.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl restart navbot navbot-moded
```

`data/localization/` and root `.env` stay where they are.

## Notes

- Workstation builds are x86_64; target images are arm64. Build on the robot or
  with `docker buildx` + qemu. Local validation: `python3 -m py_compile`,
  `pytest core/agent/tests`, and `./nb config` per platform.
- Existing robots keep their repo paths (`~/navbot_docker`,
  `/home/radxa/drone_docker`, `~/lite3_docker`); platform systemd units under
  `platforms/<p>/scripts/` reference those paths and set `NAVBOT_PLATFORM`.
- ROS 2 DDS is localhost-only per robot (`ROS_DOMAIN_ID=0`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`) so
  robots on the same LAN never mix `/tf`, `/scan` or `/map`; external access
  is through the HTTP agent / navui gateway.
