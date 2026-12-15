"""Mission files bound to a saved map (stored by navbot-moded).

Missions are small JSON files under ``<maps_root>/missions``; the agent mounts
the map data directory read-only, so writes go through the host helper.
"""

from __future__ import annotations

import json
import math
import os
import re
from pathlib import Path

MISSION_NAME_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,39}$")
MAX_WAYPOINTS = 200


class MissionError(Exception):
    """Raised when a mission payload or file is invalid."""


def validate_waypoints(waypoints) -> list[dict]:
    if not isinstance(waypoints, (list, tuple)):
        raise MissionError("waypoints must be a list")
    if not waypoints:
        raise MissionError("mission needs at least one waypoint")
    if len(waypoints) > MAX_WAYPOINTS:
        raise MissionError(f"mission is limited to {MAX_WAYPOINTS} waypoints")
    clean: list[dict] = []
    for index, item in enumerate(waypoints, start=1):
        if not isinstance(item, dict):
            raise MissionError(f"waypoint {index} must be an object")
        try:
            x = float(item["x"])
            y = float(item["y"])
            yaw = float(item.get("yaw", 0.0))
        except (KeyError, TypeError, ValueError) as exc:
            raise MissionError(
                f"waypoint {index} needs numeric x, y and yaw") from exc
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise MissionError(f"waypoint {index} values must be finite")
        clean.append({"x": x, "y": y, "yaw": yaw})
    return clean


class MissionIndex:
    """Read mission JSON files from the mounted data directory."""

    def __init__(self, root: str | os.PathLike):
        self.root = Path(root).resolve()

    def _load(self, path: Path) -> dict | None:
        try:
            resolved = path.resolve()
            if resolved.parent != self.root:
                return None
            with resolved.open("r", encoding="utf-8") as handle:
                data = json.load(handle)
            if not isinstance(data, dict):
                return None
            name = resolved.stem
            if not MISSION_NAME_RE.fullmatch(name):
                return None
            map_name = data.get("map")
            if not isinstance(map_name, str) or not map_name.strip():
                return None
            waypoints = validate_waypoints(data.get("waypoints"))
            mtime = resolved.stat().st_mtime
        except (OSError, ValueError, MissionError):
            return None
        return {
            "name": name,
            "map": map_name,
            "waypoints": waypoints,
            "waypoint_count": len(waypoints),
            "mtime": mtime,
        }

    def list(self) -> list[dict]:
        if not self.root.is_dir():
            return []
        entries: list[dict] = []
        for path in sorted(self.root.glob("*.json")):
            if path.name.startswith("."):
                continue
            entry = self._load(path)
            if entry is not None:
                entries.append(entry)
        return entries

    def get(self, name: str) -> dict | None:
        if not isinstance(name, str) or not MISSION_NAME_RE.fullmatch(name):
            return None
        path = self.root / f"{name}.json"
        if not path.is_file():
            return None
        return self._load(path)

    def maps_in_use(self) -> set[str]:
        return {entry["map"] for entry in self.list()}
