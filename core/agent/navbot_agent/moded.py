"""Client for the localhost navbot-moded host helper.

The helper owns docker compose mode transitions (mapping start/stop) and runs
outside this container so the agent never needs docker.sock.
"""

from __future__ import annotations

import json
import os
import urllib.error
import urllib.request
from urllib.parse import quote

BASE_URL = os.environ.get(
    "NAVBOT_MODED_URL", "http://127.0.0.1:8091").rstrip("/")


class ModedError(Exception):
    def __init__(self, status: int, detail: str):
        super().__init__(detail)
        self.status = status
        self.detail = detail


def _request(path: str, payload: dict | None, timeout: float) -> dict:
    data = None if payload is None else json.dumps(payload).encode()
    request = urllib.request.Request(
        BASE_URL + path,
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST" if data is not None else "GET",
    )
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return json.loads(response.read().decode())
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode(errors="replace")
        try:
            detail = json.loads(detail).get("error", detail)
        except (ValueError, AttributeError):
            pass
        raise ModedError(exc.code, detail) from exc
    except (urllib.error.URLError, OSError, TimeoutError) as exc:
        raise ModedError(
            503, f"map mode helper unavailable ({exc})") from exc
    except (ValueError, json.JSONDecodeError) as exc:
        raise ModedError(502, f"invalid helper response: {exc}") from exc


def status() -> dict:
    return _request("/status", None, timeout=8)


def start_mapping(name: str, expand: bool) -> dict:
    return _request("/mapping/start",
                    {"name": name, "expand": expand}, timeout=150)


def delete_map(name: str) -> dict:
    return _request("/maps/delete", {"name": name}, timeout=30)


def select_map(name: str) -> dict:
    return _request("/maps/select", {"name": name}, timeout=180)


def persist_map(name: str) -> dict:
    return _request("/maps/persist", {"name": name}, timeout=30)


def import_map(name: str, data: bytes) -> dict:
    url = BASE_URL + "/maps/import?name=" + quote(name, safe="")
    request = urllib.request.Request(
        url, data=data,
        headers={"Content-Type": "application/gzip"},
        method="POST")
    try:
        with urllib.request.urlopen(request, timeout=120) as response:
            return json.loads(response.read().decode())
    except urllib.error.HTTPError as exc:
        detail = exc.read().decode(errors="replace")
        try:
            detail = json.loads(detail).get("error", detail)
        except (ValueError, AttributeError):
            pass
        raise ModedError(exc.code, detail) from exc
    except (urllib.error.URLError, OSError, TimeoutError) as exc:
        raise ModedError(
            503, f"map mode helper unavailable ({exc})") from exc
    except (ValueError, json.JSONDecodeError) as exc:
        raise ModedError(502, f"invalid helper response: {exc}") from exc


def start_exploration() -> dict:
    return _request("/exploration/start", {}, timeout=180)


def stop_exploration() -> dict:
    return _request("/exploration/stop", {}, timeout=180)


def stop_mapping(name: str | None = None) -> dict:
    payload = {"name": name} if name else {}
    return _request("/mapping/stop", payload, timeout=150)


def save_mission(name: str, map_name: str, waypoints: list[dict]) -> dict:
    return _request(
        "/missions/save",
        {"name": name, "map": map_name, "waypoints": waypoints},
        timeout=30)


def delete_mission(name: str) -> dict:
    return _request("/missions/delete", {"name": name}, timeout=30)


def system_info() -> dict:
    return _request("/system/info", None, timeout=8)


def shutdown_host() -> dict:
    return _request("/system/shutdown", {}, timeout=10)
