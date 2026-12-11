# Operations — Lite3

## Boot

`scripts/navbot.service` runs `docker compose --profile nav up -d` and waits
for NTP + `/dev/mylidar`. Adjust `User`/`Group`/`WorkingDirectory` to the
perception-host account before installing.

```bash
sudo cp scripts/navbot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now navbot
sudo systemctl restart navbot        # recreate all services
```

The agent's map mode helper (`scripts/navbot-moded.service`) exposes a
localhost-only HTTP API on `:8091` for mapping/map switches; the agent calls it.

## Services

```bash
docker compose ps
docker compose up -d bringup localization
docker compose --profile nav up -d navigation agent
docker compose logs -f --tail=80 bringup
docker compose logs -f --tail=80 localization
```

`bringup` and `localization` bind-mount `config/` + `launch/`, so changes need
only `docker compose restart <service>`. `transfer` / `lite3_nodes` changes need
`docker compose build`.

## Health checks

```bash
ros2 topic hz /scan                 # ~10 Hz (RPLIDAR S3)
ros2 topic echo /imu/data --once    # motion-host IMU, frame base_link
ros2 topic echo /leg_odom2 --once   # motion-host leg odometry
ros2 topic hz /odom                 # EKF output (if use_ekf:=true)
ros2 run tf2_tools view_frames      # map -> odom -> base_link -> laser
ros2 lifecycle get /controller_server
```

## Modes

- **Static navigation** (default): `slam:=false` → `map_server` + AMCL in the
  `localization` container; map from `data/localization/active_map.yaml`.
- **Exploration / RTAB-Map**: `slam:=true` → `map→odom` + `/map` from RTAB-Map;
  nav2 keeps running.
- **Mapping session**: `--profile mapping up -d mapping`, drive, then
  `map_saver_cli` and promote to `navbot_map`.

## Agent

`agent` (profile `nav`) exposes `http://<host>:8080/api/v1/...` (status, pose,
maps, goals). Set `NAVBOT_API_TOKEN` in `.env` before exposing it beyond a
trusted LAN.
