#!/usr/bin/env python3
"""Localhost-only helper for navbot map mode transitions.

Runs as the robot service account (docker group). The agent container has host
networking and calls http://127.0.0.1:8091, so it never needs docker.sock.

The active platform comes from NAVBOT_PLATFORM (set by the systemd unit) or the
repo root .platform file; its platform.env supplies defaults such as
NAVBOT_IMAGE. Compose commands go through the ./nb wrapper.

Allowed operations are only:
  start mapping (new DB) / start mapping (extend existing DB) / stop + save
"""

from __future__ import annotations

import hashlib
import io
import json
import logging
import math
import os
import re
import subprocess
import tarfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

REPO_ROOT = Path(__file__).resolve().parents[2]


def _load_platform() -> str:
    platform = os.environ.get("NAVBOT_PLATFORM", "").strip()
    if not platform:
        marker = REPO_ROOT / ".platform"
        try:
            if marker.is_file():
                lines = marker.read_text().strip().splitlines()
                if lines:
                    platform = lines[0].strip()
        except OSError:
            pass
    if not platform:
        raise SystemExit(
            "navbot-moded: set NAVBOT_PLATFORM or create .platform in the repo root")
    env_path = REPO_ROOT / "platforms" / platform / "platform.env"
    if not env_path.is_file():
        raise SystemExit(f"navbot-moded: unknown platform {platform!r}")
    for line in env_path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        os.environ.setdefault(key.strip(), value.strip())
    os.environ["NAVBOT_PLATFORM"] = platform
    return platform


PLATFORM = _load_platform()
PROJECT = Path(os.environ.get("NAVBOT_PROJECT_DIR", str(REPO_ROOT))).resolve()
DATA = PROJECT / "data" / "localization"
MAPS = DATA / "maps"
MISSIONS = DATA / "missions"
# In the data dir (mounted read-only into the agent at /data) so the agent can
# surface mode=mapping while nav2 keeps running. Dot-prefixed: not a map.
SESSION_FILE = DATA / ".navbot-session.json"
ACTIVE_MAP_FILE = DATA / "active_map"
ACTIVE_MAP_PTR = DATA / "active_map.yaml"
HOST = os.environ.get("NAVBOT_MODED_HOST", "127.0.0.1")
PORT = int(os.environ.get("NAVBOT_MODED_PORT", "8091"))
NAME_RE = re.compile(r"^(?:maps/)?[a-z0-9][a-z0-9_-]{0,39}$")
MISSION_NAME_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,39}$")
MAP_BUNDLE_NAME_RE = re.compile(r"^maps/[a-z0-9][a-z0-9_-]{0,39}$")
MAX_MAP_BUNDLE_BYTES = int(os.environ.get(
    "NAVBOT_MAX_MAP_BUNDLE", str(100 * 1024 * 1024)))
MAX_WAYPOINTS = 200
IMAGE = os.environ.get("NAVBOT_IMAGE", "navbot:jazzy")
_NB = PROJECT / "nb"
COMPOSE = [str(_NB)] if _NB.is_file() else ["docker", "compose"]
LOCK = threading.Lock()

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)s navbot-moded: %(message)s",
)
LOG = logging.getLogger("navbot-moded")


class BadRequest(Exception):
    pass


class Conflict(Exception):
    pass


def run(cmd: list[str], timeout: int = 120,
        env: dict | None = None) -> str:
    child_env = os.environ.copy()
    child_env.setdefault(
        "PATH", "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin")
    if env:
        child_env.update(env)
    LOG.info("run: %s", " ".join(cmd))
    process = subprocess.run(
        [str(item) for item in cmd],
        cwd=str(PROJECT),
        env=child_env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    if process.returncode != 0:
        detail = (process.stderr or process.stdout or "").strip()
        raise RuntimeError(f"{' '.join(cmd[:4])} failed: {detail}")
    return (process.stdout or "").strip()


def container_running(name: str) -> bool:
    try:
        result = subprocess.run(
            ["docker", "inspect", "-f", "{{.State.Running}}", name],
            capture_output=True, text=True, timeout=10)
        return result.returncode == 0 and result.stdout.strip() == "true"
    except Exception:
        return False


def container_cmd_contains(name: str, needle: str) -> bool:
    try:
        result = subprocess.run(
            ["docker", "inspect", "-f", "{{json .Config.Cmd}}", name],
            capture_output=True, text=True, timeout=10)
        return needle in result.stdout
    except Exception:
        return False


def localization_is_slam() -> bool:
    """True when the localization container runs the RTAB-Map backend.

    slam is baked into the container command at creation, so the command is the
    authoritative backend signal (nav2 core always runs static_map:=false).
    """
    return container_cmd_contains("navbot-localization", "slam:=true")


def paths_for(name: str) -> tuple[Path, Path, str, str, str]:
    if name == "navbot_map":
        db = DATA / "navbot_rtabmap.db"
        save = DATA / "navbot_map"
        return (db, save, "/root/.ros/navbot_rtabmap.db",
                "/root/.ros/navbot_map", "navbot_map")
    base = name[len("maps/"):] if name.startswith("maps/") else name
    db = DATA / "maps" / f"{base}.db"
    save = DATA / "maps" / base
    return (db, save, f"/root/.ros/maps/{base}.db",
            f"/root/.ros/maps/{base}", f"maps/{base}")


def map_base(name: str) -> str:
    return name[len("maps/"):] if name.startswith("maps/") else name


def host_map_yaml(name: str) -> Path:
    if name == "navbot_map":
        return DATA / "navbot_map.yaml"
    return MAPS / f"{map_base(name)}.yaml"


def container_image_path(name: str) -> str:
    if name == "navbot_map":
        return "/root/.ros/navbot_map.pgm"
    return f"/root/.ros/maps/{map_base(name)}.pgm"


def read_active_map() -> str | None:
    try:
        value = ACTIVE_MAP_FILE.read_text(encoding="utf-8").strip()
    except OSError:
        return None
    return value or None


def write_active_map(name: str | None) -> None:
    try:
        if name is None:
            ACTIVE_MAP_FILE.unlink(missing_ok=True)
        else:
            ACTIVE_MAP_FILE.write_text(name + "\n", encoding="utf-8")
    except OSError:
        LOG.exception("could not update active map file")


def write_pointer_map(name: str) -> None:
    """Write DATA/active_map.yaml as a fixed boot/load pointer to `name`.

    `navigation` always uses /root/.ros/active_map.yaml, so this is the single
    switch point: map_server hot-loads that path in seconds, and a reboot picks
    up the last selected map with no container recreate.
    """
    text = host_map_yaml(name).read_text(encoding="utf-8")
    text = re.sub(r"(?m)^image:.*$",
                  f"image: {container_image_path(name)}", text)
    if not text.endswith("\n"):
        text += "\n"
    tmp = ACTIVE_MAP_PTR.with_name(".active_map.yaml.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, ACTIVE_MAP_PTR)


def persist_map(name: str) -> dict:
    """Record `name` as active and point active_map.yaml at it (no restart).

    Used by the agent together with a map_server hot-load so switching maps in
    static mode costs a couple of seconds, not a full nav2 bounce.
    """
    validate_name(name)
    if not host_map_yaml(name).is_file():
        raise Conflict(f"map not found: {name}")
    write_active_map(name)
    write_pointer_map(name)
    return {"ok": True, "active": name,
            "map_url": "/root/.ros/active_map.yaml"}


def start_navigation() -> None:
    """Static backend: map_server+AMCL in localization; nav2 core untouched.

    nav2 always runs static_map:=false, so only the localization container is
    recreated here (fast); the navigation container keeps running.
    """
    run(COMPOSE + ["--profile", "nav", "up", "-d",
                   "bringup", "localization", "navigation"],
        timeout=180,
        env={
            "NAVBOT_SLAM": "false",
            "NAVBOT_STATIC_MAP": "false",
            "NAVBOT_MAP_YAML": "/root/.ros/active_map.yaml",
        })


def select_map(name: str) -> dict:
    """Make `name` the active static map, recreating nav2 (down or SLAM)."""
    validate_name(name)
    if container_running("navbot-mapping") or read_session():
        raise Conflict("stop the mapping session before switching maps")
    if not host_map_yaml(name).is_file():
        raise Conflict(f"map not found: {name}")
    was_static = (container_running("navbot-localization")
                  and not localization_is_slam())
    write_active_map(name)
    write_pointer_map(name)
    if was_static and container_running("navbot-navigation"):
        # Reload map_server+AMCL on the new pointer; nav2 keeps running.
        run(COMPOSE + ["restart", "localization"], timeout=120)
        return {"ok": True, "active": name,
                "map_url": "/root/.ros/active_map.yaml"}
    start_navigation()
    return {"ok": True, "active": name,
            "map_url": "/root/.ros/active_map.yaml"}


def start_exploration() -> dict:
    """Run RTAB-Map SLAM + nav2 (static_map:=false) with no AMCL.

    nav2 rides on RTAB-Map's /map and map->odom, so navigation is active with
    no saved map - useful for exploring before a map exists.
    """
    if container_running("navbot-mapping") or read_session():
        raise Conflict("stop the mapping session before exploration")
    run(COMPOSE + ["up", "-d", "bringup"], timeout=120)
    run(COMPOSE + ["--profile", "nav", "up", "-d",
                   "localization", "navigation"],
        timeout=180,
        env={"NAVBOT_SLAM": "true", "NAVBOT_STATIC_MAP": "false"})
    return {"ok": True, "mode": "exploration"}


def stop_exploration() -> dict:
    name = read_active_map()
    if not name:
        raise Conflict("no saved map to return to; select a map or start mapping")
    return select_map(name)


def read_session() -> dict | None:
    try:
        with SESSION_FILE.open("r", encoding="utf-8") as handle:
            data = json.load(handle)
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def write_session(data: dict | None) -> None:
    try:
        if data is None:
            SESSION_FILE.unlink(missing_ok=True)
        else:
            SESSION_FILE.write_text(json.dumps(data), encoding="utf-8")
    except OSError:
        LOG.exception("could not update session file")


def validate_name(name: str) -> str:
    if not isinstance(name, str) or not NAME_RE.match(name):
        raise BadRequest(
            "map name must be lowercase letters, digits, '-' or '_' "
            "(max 40); expand names may start with 'maps/'")
    return name


def start_mapping(name: str, expand: bool) -> dict:
    validate_name(name)
    if name == "navbot_map" and not expand:
        raise Conflict("navbot_map is reserved; choose another name")
    db, save, c_db, c_save, map_name = paths_for(name)
    MAPS.mkdir(parents=True, exist_ok=True)

    if expand:
        if not db.is_file():
            raise Conflict(f"{name} has no RTAB-Map database to extend")
    else:
        if db.exists():
            backup = db.with_name(
                f"{db.name}.bak-{time.strftime('%Y%m%d-%H%M%S')}")
            db.replace(backup)
            LOG.info("backed up %s to %s", db, backup)

    if container_running("navbot-mapping"):
        raise Conflict("mapping is already running")

    if not container_running("navbot-bringup"):
        run(COMPOSE + ["up", "-d", "bringup"], timeout=120)
    # Keep nav2 running through the mapping session; only swap odometry/map
    # source (stop localization, start the mapping container).
    run(COMPOSE + ["--profile", "nav", "up", "-d", "navigation"],
        timeout=150, env={"NAVBOT_STATIC_MAP": "false"})
    run(COMPOSE + ["stop", "localization"], timeout=120)
    try:
        run(
            COMPOSE + ["--profile", "mapping", "up", "-d", "mapping"],
            timeout=150,
            env={"NAVBOT_MAP_DB": c_db},
        )
    except Exception:
        LOG.exception("mapping start failed; restoring localization")
        try:
            start_navigation()
        except Exception:
            LOG.exception("localization restore failed")
        raise

    session = {
        "name": name,
        "map_name": map_name,
        "expand": bool(expand),
        "db": str(db),
        "save": str(save),
        "container_db": c_db,
        "container_save": c_save,
        "started": time.time(),
    }
    write_session(session)
    return {"ok": True, **session}


def stop_mapping(name: str | None) -> dict:
    session = read_session()
    if name:
        validate_name(name)
    elif session:
        name = session.get("name")
    if not name:
        raise BadRequest("mapping session name is required")
    if session and session.get("name") and name != session["name"]:
        raise Conflict(
            f"active mapping session is {session['name']}, not {name}")
    validate_name(name)
    db, save, c_db, c_save, map_name = paths_for(name)

    if not container_running("navbot-mapping"):
        raise Conflict("mapping is not running")

    MAPS.mkdir(parents=True, exist_ok=True)
    save_cmd = (
        "source /opt/ros/jazzy/setup.bash && "
        "source /ws/install/setup.bash && "
        f"ros2 run nav2_map_server map_saver_cli -f {c_save} "
        "--ros-args -p save_map_timeout:=20.0")
    last_error = None
    for attempt in range(1, 4):
        try:
            run(
                ["docker", "exec", "navbot-mapping", "bash", "-lc", save_cmd],
                timeout=90,
            )
            last_error = None
            break
        except Exception as exc:
            last_error = exc
            LOG.warning("map_saver attempt %d failed: %s", attempt, exc)
            time.sleep(3)
    if last_error is not None:
        raise last_error

    run(COMPOSE + ["stop", "mapping"], timeout=120)
    # Boot navigation straight into the map that was just saved.
    write_active_map(map_name)
    write_pointer_map(map_name)
    start_navigation()
    write_session(None)
    return {
        "ok": True,
        "name": name,
        "map_name": map_name,
        "saved": c_save,
        "db": c_db,
    }


def delete_map(name: str) -> dict:
    validate_name(name)
    if name == "navbot_map":
        raise Conflict("navbot_map is reserved and cannot be deleted")
    if container_running("navbot-mapping") or read_session():
        raise Conflict("stop the mapping session before deleting maps")
    base = name[len("maps/"):] if name.startswith("maps/") else name
    if base in ("", "navbot_map"):
        raise Conflict("navbot_map is reserved and cannot be deleted")
    save = MAPS / base
    files = [save.with_suffix(".yaml"), save.with_suffix(".pgm"),
             save.with_suffix(".db")]
    existing = [path for path in files if path.is_file()]
    if not existing:
        raise Conflict(f"map files not found for {name}")

    # Map files are root-owned on the host. Run a one-shot container as root
    # with the data directory writable instead of giving the helper sudo.
    run([
        "docker", "run", "--rm", "--user", "root",
        "-v", f"{DATA}:/data",
        IMAGE, "rm", "-f",
        *[f"/data/maps/{path.name}" for path in existing],
    ], timeout=30)
    remaining = [path for path in files if path.is_file()]
    if remaining:
        raise RuntimeError(
            "could not delete " + ", ".join(path.name for path in remaining))
    LOG.info("deleted map %s (%s)", name,
             ", ".join(path.name for path in existing))
    return {
        "ok": True,
        "name": name,
        "deleted": [path.name for path in existing],
    }


def import_map(name: str, bundle: bytes) -> dict:
    if not isinstance(name, str) or not MAP_BUNDLE_NAME_RE.match(name):
        raise BadRequest("map name must be maps/<lowercase letters, digits, '-', '_'>")
    base = name[len("maps/"):]
    if base == "navbot_map":
        raise BadRequest("navbot_map is reserved")
    if not bundle or len(bundle) > MAX_MAP_BUNDLE_BYTES:
        raise BadRequest("map bundle size is invalid")
    if container_running("navbot-mapping") or read_session():
        raise Conflict("stop the mapping session before importing maps")
    if read_active_map() == name:
        raise Conflict("map is active; switch maps first")

    try:
        files: dict[str, bytes] = {}
        with tarfile.open(fileobj=io.BytesIO(bundle), mode="r:gz") as tf:
            for member in tf.getmembers():
                if not member.isfile():
                    continue
                fname = member.name
                if (not fname or "/" in fname or "\\" in fname or
                        fname.startswith(".") or fname in (".", "..")):
                    raise BadRequest("unsafe filename in map bundle")
                if member.size < 0 or member.size > MAX_MAP_BUNDLE_BYTES:
                    raise BadRequest("map file too large")
                handle = tf.extractfile(member)
                if handle is None:
                    raise BadRequest("invalid map bundle file")
                files[fname] = handle.read()
    except tarfile.TarError as exc:
        raise BadRequest(f"invalid map bundle: {exc}") from exc

    manifest_raw = files.pop("manifest.json", None)
    if manifest_raw is None:
        raise BadRequest("map bundle missing manifest")
    try:
        manifest = json.loads(manifest_raw.decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as exc:
        raise BadRequest("invalid map manifest") from exc
    if not isinstance(manifest, dict) or manifest.get("format") != 1:
        raise BadRequest("unsupported map manifest")
    if manifest.get("name") != name:
        raise BadRequest("map bundle name mismatch")
    if not files:
        raise BadRequest("map bundle has no files")

    digest = hashlib.sha256()
    for fname in sorted(files):
        data = files[fname]
        digest.update(fname.encode("utf-8"))
        digest.update(b"\0")
        digest.update(hashlib.sha256(data).digest())
    digest_hex = digest.hexdigest()
    if manifest.get("hash") != digest_hex:
        raise BadRequest("map bundle hash mismatch")

    yaml_name = f"{base}.yaml"
    if yaml_name not in files:
        raise BadRequest(f"map bundle missing {yaml_name}")
    yaml_text = files[yaml_name].decode("utf-8", errors="replace")
    image_name = None
    for line in yaml_text.splitlines():
        match = re.match(r"\s*image\s*:\s*(.+?)\s*(?:#.*)?$", line)
        if match:
            image_name = match.group(1).strip().strip("'\"")
            break
    if not image_name or image_name not in files:
        raise BadRequest("map image missing from bundle")
    if "/" in image_name or "\\" in image_name:
        raise BadRequest("invalid image filename")
    expected = {yaml_name, image_name}
    db_name = f"{base}.db"
    if db_name in files:
        expected.add(db_name)
    extras = set(files) - expected
    if extras:
        raise BadRequest("unexpected files in bundle: " + ", ".join(sorted(extras)))

    final_paths = {fname: MAPS / fname for fname in files}
    existing = [str(p) for p in final_paths.values() if p.exists()]
    if existing:
        raise Conflict(f"map already exists: {name}")
    MAPS.mkdir(parents=True, exist_ok=True)
    temp_paths: dict[str, Path] = {}
    try:
        for fname, data in files.items():
            tmp = MAPS / f".{fname}.{os.getpid()}.tmp"
            with open(tmp, "wb") as handle:
                handle.write(data)
            os.chmod(tmp, 0o644)
            temp_paths[fname] = tmp
        for fname in sorted(files, key=lambda item: (item == yaml_name, item)):
            os.replace(temp_paths.pop(fname), final_paths[fname])
    except Exception:
        for tmp in temp_paths.values():
            try:
                tmp.unlink()
            except OSError:
                pass
        raise
    LOG.info("imported map %s (%d files, hash %s)",
             name, len(files), digest_hex)
    return {
        "ok": True,
        "name": name,
        "hash": digest_hex,
        "files": sorted(files),
        "size": len(bundle),
    }


def validate_mission_name(name: str) -> str:
    if not isinstance(name, str) or not MISSION_NAME_RE.match(name):
        raise BadRequest(
            "mission name must be lowercase letters, digits, '-' or '_' "
            "(max 40)")
    return name


def validate_waypoints(waypoints) -> list[dict]:
    if not isinstance(waypoints, list) or not waypoints:
        raise BadRequest("mission needs at least one waypoint")
    if len(waypoints) > MAX_WAYPOINTS:
        raise BadRequest(f"mission is limited to {MAX_WAYPOINTS} waypoints")
    clean = []
    for index, item in enumerate(waypoints, start=1):
        if not isinstance(item, dict):
            raise BadRequest(f"waypoint {index} must be an object")
        try:
            x = float(item["x"])
            y = float(item["y"])
            yaw = float(item.get("yaw", 0.0))
        except (KeyError, TypeError, ValueError) as exc:
            raise BadRequest(
                f"waypoint {index} needs numeric x, y and yaw") from exc
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise BadRequest(f"waypoint {index} values must be finite")
        clean.append({
            "x": x,
            "y": y,
            "yaw": math.atan2(math.sin(yaw), math.cos(yaw)),
        })
    return clean


def save_mission(name: str, map_name: str, waypoints) -> dict:
    validate_mission_name(name)
    validate_name(map_name)
    if not host_map_yaml(map_name).is_file():
        raise Conflict(f"map not found: {map_name}")
    clean = validate_waypoints(waypoints)
    MISSIONS.mkdir(parents=True, exist_ok=True)
    record = {
        "name": name,
        "map": map_name,
        "waypoints": clean,
        "updated": time.time(),
    }
    target = MISSIONS / f"{name}.json"
    tmp = MISSIONS / f".{name}.json.tmp"
    tmp.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    os.replace(tmp, target)
    LOG.info("saved mission %s (%d waypoints, map %s)",
             name, len(clean), map_name)
    return {
        "ok": True,
        "name": name,
        "map": map_name,
        "waypoint_count": len(clean),
        "mtime": target.stat().st_mtime,
    }


def delete_mission(name: str) -> dict:
    validate_mission_name(name)
    target = MISSIONS / f"{name}.json"
    if not target.is_file():
        raise Conflict(f"mission not found: {name}")
    target.unlink()
    LOG.info("deleted mission %s", name)
    return {"ok": True, "name": name}


def status() -> dict:
    session = read_session()
    return {
        "ok": True,
        "session": session,
        "active_map": read_active_map(),
        "localization_slam": localization_is_slam(),
        "containers": {
            "bringup": container_running("navbot-bringup"),
            "localization": container_running("navbot-localization"),
            "navigation": container_running("navbot-navigation"),
            "mapping": container_running("navbot-mapping"),
        },
    }


def system_info() -> dict:
    uptime = None
    try:
        uptime = float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, ValueError, IndexError):
        pass
    uname = os.uname()
    return {
        "hostname": uname.nodename,
        "kernel": uname.release,
        "uptime_s": uptime,
        "time": time.time(),
    }


def _poweroff() -> None:
    command = ["sudo", "-n", "/bin/systemctl", "poweroff"]
    try:
        process = subprocess.run(
            command, capture_output=True, text=True, timeout=30)
        if process.returncode != 0:
            LOG.error("poweroff failed: %s",
                      (process.stderr or process.stdout).strip())
        else:
            LOG.info("poweroff requested")
    except Exception:
        LOG.exception("poweroff failed")


def request_shutdown() -> dict:
    timer = threading.Timer(1.5, _poweroff)
    timer.daemon = True
    timer.start()
    LOG.info("poweroff scheduled")
    return {"ok": True, "state": "shutting_down"}


class Handler(BaseHTTPRequestHandler):
    server_version = "navbot-moded/0.1"

    def log_message(self, fmt, *args):
        LOG.info(fmt, *args)

    def _send(self, code: int, payload: dict) -> None:
        body = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if self.path in ("/healthz", "/status"):
            self._send(200, status())
        elif self.path == "/system/info":
            self._send(200, system_info())
        else:
            self._send(404, {"error": "not found"})

    def _handle_map_import(self, query: str) -> None:
        try:
            params = parse_qs(query)
            name = (params.get("name") or [""])[0]
            try:
                length = int(self.headers.get("Content-Length", "0") or 0)
            except ValueError:
                raise BadRequest("invalid Content-Length")
            if length <= 0 or length > MAX_MAP_BUNDLE_BYTES:
                raise BadRequest("map bundle size is invalid")
            data = self.rfile.read(length)
            with LOCK:
                result = import_map(name, data)
            self._send(200, result)
        except BadRequest as exc:
            self._send(400, {"error": str(exc)})
        except Conflict as exc:
            self._send(409, {"error": str(exc)})
        except Exception as exc:
            LOG.exception("map import failed")
            self._send(500, {"error": str(exc)})

    def do_POST(self) -> None:
        parsed = urlsplit(self.path)
        if parsed.path == "/maps/import":
            self._handle_map_import(parsed.query)
            return
        if parsed.path not in (
                "/mapping/start", "/mapping/stop", "/maps/delete",
                "/maps/select", "/maps/persist",
                "/missions/save", "/missions/delete",
                "/system/shutdown",
                "/exploration/start", "/exploration/stop"):
            self._send(404, {"error": "not found"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise BadRequest("JSON object expected")
        except (ValueError, BadRequest) as exc:
            self._send(400, {"error": str(exc)})
            return

        try:
            with LOCK:
                if self.path == "/mapping/start":
                    result = start_mapping(
                        body.get("name", ""),
                        bool(body.get("expand", False)))
                elif self.path == "/maps/delete":
                    result = delete_map(body.get("name", ""))
                elif self.path == "/maps/select":
                    result = select_map(body.get("name", ""))
                elif self.path == "/maps/persist":
                    result = persist_map(body.get("name", ""))
                elif self.path == "/missions/save":
                    result = save_mission(
                        body.get("name", ""),
                        body.get("map", ""),
                        body.get("waypoints"))
                elif self.path == "/missions/delete":
                    result = delete_mission(body.get("name", ""))
                elif self.path == "/system/shutdown":
                    result = request_shutdown()
                elif self.path == "/exploration/start":
                    result = start_exploration()
                elif self.path == "/exploration/stop":
                    result = stop_exploration()
                else:
                    result = stop_mapping(body.get("name"))
            self._send(200, result)
        except BadRequest as exc:
            self._send(400, {"error": str(exc)})
        except Conflict as exc:
            self._send(409, {"error": str(exc)})
        except subprocess.TimeoutExpired as exc:
            LOG.exception("command timed out")
            self._send(504, {"error": f"command timed out: {exc}"})
        except Exception as exc:
            LOG.exception("operation failed")
            self._send(500, {"error": str(exc)})


def boot_reconcile() -> None:
    """Pick the boot mode once, on a fresh boot only.

    - saved/active map exists -> static navigation (AMCL) on it
    - no map at all          -> exploration (RTAB-Map SLAM + nav2) so nav is up
    Skipped on plain service restarts (uptime high) and during a mapping session.
    """
    try:
        uptime = float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, ValueError, IndexError):
        uptime = 0.0
    if uptime > 240:
        return
    if container_running("navbot-mapping"):
        return
    if read_session():
        write_session(None)  # stale (no mapping container): not a real session
    active = read_active_map()
    if active is None and (DATA / "navbot_map.yaml").is_file():
        active = "navbot_map"
        write_active_map(active)
    try:
        if active and host_map_yaml(active).is_file():
            write_pointer_map(active)
            if (container_running("navbot-localization")
                    and not localization_is_slam()
                    and container_running("navbot-navigation")):
                LOG.info("boot: static backend already up on %s", active)
                return
            LOG.info("boot: starting static backend on %s", active)
            start_navigation()
        else:
            LOG.info("boot: no saved map, starting exploration")
            start_exploration()
    except Exception:
        LOG.exception("boot reconcile failed")


def main() -> None:
    if not PROJECT.is_dir():
        raise SystemExit(f"project directory does not exist: {PROJECT}")
    MAPS.mkdir(parents=True, exist_ok=True)
    MISSIONS.mkdir(parents=True, exist_ok=True)
    boot_reconcile()
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    LOG.info("listening on http://%s:%d (project %s)", HOST, PORT, PROJECT)
    server.serve_forever()


if __name__ == "__main__":
    main()
