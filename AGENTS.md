# AGENTS.md

Operational notes for agent sessions working in this repo (public repo — keep
secrets out). The repo is a shared core + per-platform overlays for three robot
stacks.

## Layout / rules

- `core/` is platform-neutral and must stay that way: `core/agent/navbot_agent`
  (FastAPI + rclpy), `core/docker/Dockerfile.agent`, `core/ros/src/`
  (`navbot_goal_bridge`), `core/scripts/navbot-moded.py`, `core/docs/API.md`.
- `platforms/<navbot|drone|lite3>/` owns everything platform-specific:
  `compose.override.yaml`, `platform.env`, `docker/`, `ros/src/` (ROS packages
  and node configs/launch files), `scripts/` (systemd/udev), `docs/`,
  `.env.example`. Only that platform's Dockerfile copies it into its image.
- Base `compose.yaml` defines shared services (`bringup`, `localization`,
  `mapping`, `navigation`, `agent`); platform overrides add commands, mounts,
  env, and extra services (`drone/micro-ros`, `navbot/arm`).
- Platform-only agent features use the extension seam: `platforms/navbot/agent-ext`
  is mounted at `/app/agent/navbot_agent/platform_ext` (implements
  `StateExtension`, `NodeExtension`, `register_routes`). Core detects it if
  present; never fork core agent files per platform.
- Platform selection: `./nb` reads `$NAVBOT_PLATFORM` or `./.platform`, loads
  `platforms/<p>/platform.env`, then runs `docker compose -p <project> -f
  compose.yaml -f platforms/<p>/compose.override.yaml [--env-file .env]`.
- Data (`data/localization/...`), root `.env`, and root `.platform` are untracked
  and live at the repo root on each robot.
- Base `compose.yaml` keeps DDS loopback-only (`ROS_DOMAIN_ID=0`,
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `ROS_LOCALHOST_ONLY=1`); platform
  overrides that duplicate the ROS env block must keep the same values.
- Map bundle sync: `GET/PUT /api/v1/maps/<name>/bundle` (deterministic tar.gz +
  manifest/hash; import via `navbot-moded` only for `maps/<name>`, refuses
  existing/active/mapping; `.db` included when present).
- Submodules: `platforms/navbot/ros/src/ld06`, `platforms/drone/ros/src/ld06`
  (both → `N-rwal/ld06`), `platforms/lite3/ros/src/sllidar_ros2`.
  They are compiled into the image; config/launch dirs are bind-mounted.
- Long-lived branch is `main` (all platforms). Pre-restructure branches are
  archived as tags `archive/pre-restructure-{main,drone,lite3}`.

## Common commands

```bash
# select platform once per checkout
echo navbot > .platform        # or drone / lite3

./nb config --services                          # validate compose for the platform
./nb --profile nav --profile mapping --profile arm config
./nb build                                      # platform ROS image
./nb build agent                                # shared agent image
./nb --profile nav up -d
./nb --profile arm up -d arm                    # navbot only
./nb ps
./nb logs -f --tail=80 localization
./nb restart localization                       # reload EKF/launch
./nb --profile nav down

# validation
python3 -m py_compile core/agent/navbot_agent/*.py core/scripts/navbot-moded.py platforms/navbot/agent-ext/*.py
pytest core/agent/tests
```

## Workflow reminders

- Core API/agent change: rebuild only `agent` (`./nb build agent`) and recreate
  it (`./nb --profile nav up -d agent`); no colcon rebuild.
- Core host helper change: restart `navbot-moded` systemd unit; it invokes `./nb`.
- Platform config/launch change: edit under `platforms/<p>/ros/src/navbot_docker_bringup/{config,launch}`
  and `./nb restart <service>` (bind-mounted).
- Platform package/Dockerfile/submodule change: `./nb build` on the robot.
- Keep systemd units in `platforms/<p>/scripts/` in sync with repo paths
  (`<repo>/nb`, `<repo>/core/scripts/navbot-moded.py`) and `NAVBOT_PLATFORM`.
- Do not reintroduce `docker compose` directly without the platform override;
  use `./nb`.
- Workstation is x86_64; target images are arm64. Build on the robot or with
  buildx/qemu; locally validate syntax/tests and `./nb config`.
