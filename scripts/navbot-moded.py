#!/usr/bin/env python3
"""Localhost-only helper for navbot map mode transitions.

Runs as `vrtb` (docker group) on the robot. The agent container has host
networking and calls http://127.0.0.1:8091, so it never needs docker.sock.

Allowed operations are only:
  start mapping (new DB) / start mapping (extend existing DB) / stop + save
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PROJECT = Path(os.environ.get(
    "NAVBOT_PROJECT_DIR", "/home/vrtb/navbot_docker")).resolve()
DATA = PROJECT / "data" / "localization"
MAPS = DATA / "maps"
SESSION_FILE = Path("/tmp/navbot-moded-session.json")
HOST = os.environ.get("NAVBOT_MODED_HOST", "127.0.0.1")
PORT = int(os.environ.get("NAVBOT_MODED_PORT", "8091"))
NAME_RE = re.compile(r"^(?:maps/)?[a-z0-9][a-z0-9_-]{0,39}$")
COMPOSE = ["docker", "compose"]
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
        cmd[:3] + [str(item) for item in cmd[3:]],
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


def validate_anchor(anchor) -> list[float] | None:
    if not anchor:
        return None
    if not isinstance(anchor, (list, tuple)) or len(anchor) < 3:
        raise BadRequest("anchor must be [x, y, yaw]")
    try:
        values = [float(anchor[0]), float(anchor[1]), float(anchor[2])]
    except (TypeError, ValueError) as exc:
        raise BadRequest("anchor must be numeric") from exc
    if not all(math.isfinite(value) for value in values):
        raise BadRequest("anchor must be finite")
    return values


def adjust_saved_map_origin(save: Path, container_save: str,
                            anchor: list[float]) -> None:
    yaml_path = Path(str(save) + ".yaml")
    try:
        text = yaml_path.read_text(encoding="utf-8")
    except OSError as exc:
        raise RuntimeError(f"cannot read saved map {yaml_path}: {exc}") from exc
    match = re.search(r"(?m)^origin:\s*\[([^\]]+)\]", text)
    if not match:
        raise RuntimeError(f"origin not found in {yaml_path}")
    try:
        values = [float(item) for item in match.group(1).split(",")]
        ox, oy, oyaw = values[0], values[1], values[2]
    except (IndexError, ValueError) as exc:
        raise RuntimeError(f"invalid origin in {yaml_path}") from exc
    ax, ay, ayaw = anchor
    c = math.cos(ayaw)
    s = math.sin(ayaw)
    nx = ax + c * ox - s * oy
    ny = ay + s * ox + c * oy
    nyaw = math.atan2(math.sin(ayaw + oyaw), math.cos(ayaw + oyaw))
    replacement = f"origin: [{nx:.6f}, {ny:.6f}, {nyaw:.6f}]"
    # map_saver writes as root inside the container; edit it there.
    run(
        ["docker", "exec", "navbot-mapping", "sed", "-i", "-E",
         f"s/^origin:.*/{replacement}/", f"{container_save}.yaml"],
        timeout=30,
    )
    LOG.info("shifted map origin to %s", replacement)


def start_mapping(name: str, expand: bool,
                  anchor=None) -> dict:
    validate_name(name)
    anchor = validate_anchor(anchor)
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
    run(COMPOSE + ["stop", "localization", "navigation"], timeout=120)
    try:
        run(
            COMPOSE + ["--profile", "mapping", "up", "-d", "mapping"],
            timeout=150,
            env={"NAVBOT_MAP_DB": c_db},
        )
    except Exception:
        LOG.exception("mapping start failed; restoring navigation")
        try:
            run(COMPOSE + ["--profile", "nav", "up", "-d",
                           "bringup", "localization", "navigation"], timeout=150)
        except Exception:
            LOG.exception("navigation restore failed")
        raise

    session = {
        "name": name,
        "map_name": map_name,
        "expand": bool(expand),
        "anchor": anchor,
        "apply_anchor": bool(anchor) and not expand,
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

    session = read_session() or {}
    if session.get("apply_anchor") and session.get("anchor"):
        adjust_saved_map_origin(
            Path(session["save"]), session["container_save"],
            session["anchor"])

    run(COMPOSE + ["stop", "mapping"], timeout=120)
    run(COMPOSE + ["--profile", "nav", "up", "-d",
                   "bringup", "localization", "navigation"], timeout=150)
    write_session(None)
    return {
        "ok": True,
        "name": name,
        "map_name": map_name,
        "saved": c_save,
        "db": c_db,
    }


def status() -> dict:
    session = read_session()
    return {
        "ok": True,
        "session": session,
        "containers": {
            "bringup": container_running("navbot-bringup"),
            "localization": container_running("navbot-localization"),
            "navigation": container_running("navbot-navigation"),
            "mapping": container_running("navbot-mapping"),
        },
    }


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
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self) -> None:
        if self.path not in ("/mapping/start", "/mapping/stop"):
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
                        bool(body.get("expand", False)),
                        body.get("anchor"))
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


def main() -> None:
    if not PROJECT.is_dir():
        raise SystemExit(f"project directory does not exist: {PROJECT}")
    MAPS.mkdir(parents=True, exist_ok=True)
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    LOG.info("listening on http://%s:%d (project %s)", HOST, PORT, PROJECT)
    server.serve_forever()


if __name__ == "__main__":
    main()
