"""Static map discovery and PGM -> PNG preview rendering.

Only the Python standard library is used for rendering (zlib/struct), so the
agent image does not need Pillow. YAML parsing uses PyYAML, which is already
present in the navbot:jazzy image.
"""

from __future__ import annotations

import gzip
import hashlib
import io
import json
import os
import struct
import tarfile
import threading
import time
import zlib
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import quote

import yaml

MAX_PIXELS = 16_000_000
PNG_SIG = b"\x89PNG\r\n\x1a\n"
_WS = b" \t\r\n\v\f"


class MapError(Exception):
    """Raised when a map file cannot be parsed or rendered."""


@dataclass
class MapEntry:
    name: str
    yaml_path: Path
    image_path: Path | None
    image_name: str | None
    resolution: float | None
    width: int | None
    height: int | None
    origin: list[float] | None
    negate: bool
    mtime: float
    db_name: str | None
    expandable: bool

    @property
    def preview_available(self) -> bool:
        return (
            self.image_path is not None
            and self.image_path.suffix.lower() == ".pgm"
        )

    def to_dict(self, base_url: str = "/api/v1/maps") -> dict:
        preview_url = None
        if self.preview_available:
            preview_url = f"{base_url}/{quote(self.name, safe='/')}/preview.png"
        return {
            "name": self.name,
            "yaml": self.yaml_path.name,
            "image": self.image_name,
            "resolution": self.resolution,
            "width": self.width,
            "height": self.height,
            "origin": self.origin,
            "negate": self.negate,
            "mtime": self.mtime,
            "preview_url": preview_url,
            "preview_available": self.preview_available,
            "db": self.db_name,
            "expandable": self.expandable,
        }


class MapIndex:
    """Index *.yaml maps under a mounted directory and render previews."""

    def __init__(self, root: str | os.PathLike, cache_dir: str | os.PathLike):
        self.root = Path(root).resolve()
        self.cache_dir = Path(cache_dir)
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._match_cache: tuple[tuple, str | None] | None = None
        self._match_at = 0.0

    def _iter_entries(self):
        if not self.root.is_dir():
            return
        for yaml_path in sorted(self.root.rglob("*.yaml")):
            try:
                entry = self._load(yaml_path)
            except Exception:
                continue
            if entry is not None:
                yield entry

    def _load(self, yaml_path: Path) -> MapEntry | None:
        resolved = yaml_path.resolve()
        if resolved != self.root and self.root not in resolved.parents:
            return None
        rel = resolved.relative_to(self.root)
        if any(part.startswith(".") for part in rel.parts):
            return None
        try:
            with resolved.open("r", encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
        except Exception:
            return None
        if not isinstance(data, dict):
            return None

        image_name = data.get("image")
        image_path = None
        if isinstance(image_name, str) and image_name.strip():
            candidate = (resolved.parent / image_name).resolve()
            if candidate == self.root or self.root in candidate.parents:
                if candidate.is_file():
                    image_path = candidate

        width = height = None
        if image_path is not None and image_path.suffix.lower() == ".pgm":
            try:
                magic, width, height, _maxval, _offset = _read_pnm_header(
                    image_path)
                if magic not in ("P5", "P2"):
                    width = height = None
            except Exception:
                width = height = None

        origin = data.get("origin")
        if isinstance(origin, (list, tuple)) and len(origin) >= 3:
            try:
                origin = [float(origin[0]), float(origin[1]), float(origin[2])]
            except (TypeError, ValueError):
                origin = None
        else:
            origin = None

        try:
            resolution = data.get("resolution")
            resolution = float(resolution) if resolution is not None else None
        except (TypeError, ValueError):
            resolution = None

        try:
            mtime = resolved.stat().st_mtime
        except OSError:
            return None

        name = str(rel.with_suffix("")).replace(os.sep, "/")
        # active_map.yaml is the boot/switch pointer (not a user-facing map).
        if name == "active_map":
            return None
        if name == "navbot_map":
            db_name = "navbot_rtabmap.db"
        else:
            base = name[len("maps/"):] if name.startswith("maps/") else name
            db_name = f"maps/{base}.db"
        db_path = self.root / db_name
        expandable = db_path.is_file()

        return MapEntry(
            name=name,
            yaml_path=resolved,
            image_path=image_path,
            image_name=image_name if isinstance(image_name, str) else None,
            resolution=resolution,
            width=width,
            height=height,
            origin=origin,
            negate=bool(data.get("negate", False)),
            mtime=mtime,
            db_name=db_name,
            expandable=expandable,
        )

    def list(self) -> list[MapEntry]:
        return list(self._iter_entries())

    def get(self, name: str) -> MapEntry | None:
        if not name or name.startswith("/"):
            return None
        parts = Path(name).parts
        if any(part == ".." for part in parts):
            return None
        if name.endswith(".yaml"):
            name = name[:-5]
        for entry in self._iter_entries():
            if entry.name == name:
                return entry
        return None

    def match_active(self, active: dict | None) -> str | None:
        """Best-effort name of the map currently published on /map."""
        if not active:
            return None
        width = active.get("width")
        height = active.get("height")
        resolution = active.get("resolution")
        origin = active.get("origin")
        key = (
            width,
            height,
            round(float(resolution), 9) if resolution is not None else None,
            tuple(round(float(v), 4) for v in (origin or [])),
        )
        now = time.monotonic()
        with self._lock:
            if (
                self._match_cache is not None
                and self._match_cache[0] == key
                and now - self._match_at < 10.0
            ):
                return self._match_cache[1]

        matches: list[str] = []
        for entry in self._iter_entries():
            if entry.width != width or entry.height != height:
                continue
            if (
                entry.resolution is not None
                and resolution is not None
                and abs(entry.resolution - resolution) > 1e-9
            ):
                continue
            if entry.origin is not None and origin is not None:
                if any(
                    abs(float(a) - float(b)) > 1e-3
                    for a, b in zip(entry.origin, origin)
                ):
                    continue
            matches.append(entry.name)
        name = matches[0] if len(matches) == 1 else None
        with self._lock:
            self._match_cache = (key, name)
            self._match_at = now
        return name

    def preview_png(self, entry: MapEntry) -> tuple[bytes, str]:
        if not entry.preview_available or entry.image_path is None:
            raise MapError("no pgm preview for this map")
        img_stat = entry.image_path.stat()
        yaml_stat = entry.yaml_path.stat()
        token = (
            f"{img_stat.st_mtime_ns}-{img_stat.st_size}-"
            f"{yaml_stat.st_mtime_ns}-{int(entry.negate)}"
        )
        key = hashlib.sha256(
            f"{entry.image_path}|{token}".encode()
        ).hexdigest()[:16]
        cache_path = self.cache_dir / f"{key}.png"
        etag = f'"{key}"'
        with self._lock:
            if cache_path.is_file():
                return cache_path.read_bytes(), etag
            data = pgm_to_png(entry.image_path, negate=entry.negate)
            tmp = cache_path.with_suffix(".tmp")
            tmp.write_bytes(data)
            tmp.replace(cache_path)
            return data, etag


BUNDLE_FORMAT = 1


def map_files_digest(files: dict[str, bytes]) -> str:
    digest = hashlib.sha256()
    for name in sorted(files):
        data = files[name]
        digest.update(name.encode("utf-8"))
        digest.update(b"\0")
        digest.update(hashlib.sha256(data).digest())
    return digest.hexdigest()


def build_bundle(root: str | os.PathLike, entry: MapEntry) -> tuple[bytes, str]:
    """Return a deterministic tar.gz bundle of yaml + image (+ optional db)."""
    if not entry.name.startswith("maps/"):
        raise MapError("only maps/<name> maps can be exported")
    root_path = Path(root)
    files: dict[str, bytes] = {}

    def add(path: Path) -> None:
        name = path.name
        if not name or "/" in name or "\\" in name or name == "manifest.json":
            raise MapError(f"unsafe map filename: {name!r}")
        if name in files:
            raise MapError(f"duplicate map filename: {name}")
        try:
            files[name] = path.read_bytes()
        except OSError as exc:
            raise MapError(f"cannot read map file {name}: {exc}") from exc

    add(entry.yaml_path)
    if entry.image_path is not None:
        add(entry.image_path)
    if entry.db_name:
        db_path = root_path / entry.db_name
        if db_path.is_file():
            add(db_path)

    digest = map_files_digest(files)
    manifest = {
        "format": BUNDLE_FORMAT,
        "name": entry.name,
        "hash": digest,
        "files": {
            name: {
                "size": len(data),
                "sha256": hashlib.sha256(data).hexdigest(),
            }
            for name, data in sorted(files.items())
        },
    }
    manifest_bytes = json.dumps(
        manifest, sort_keys=True, separators=(",", ":")).encode("utf-8")
    out = io.BytesIO()
    with gzip.GzipFile(fileobj=out, mode="wb", mtime=0) as gz:
        with tarfile.open(fileobj=gz, mode="w") as tf:
            members = [("manifest.json", manifest_bytes)] + sorted(files.items())
            for name, data in members:
                info = tarfile.TarInfo(name)
                info.size = len(data)
                info.mtime = 0
                info.mode = 0o644
                info.uid = info.gid = 0
                info.uname = info.gname = ""
                tf.addfile(info, io.BytesIO(data))
    return out.getvalue(), digest


def _read_pnm_header(path: Path) -> tuple[str, int, int, int, int]:
    """Return magic, width, height, maxval and the pixel-data offset."""
    with path.open("rb") as fh:
        tokens: list[bytes] = []
        while len(tokens) < 4:
            ch = fh.read(1)
            if not ch:
                raise MapError("truncated pgm header")
            if ch == b"#":
                fh.readline()
                continue
            if ch in _WS:
                continue
            token = ch
            while True:
                nxt = fh.read(1)
                if not nxt or nxt in _WS:
                    break
                if nxt == b"#":
                    fh.readline()
                    break
                token += nxt
            tokens.append(token)
        try:
            magic = tokens[0].decode("ascii")
            width = int(tokens[1])
            height = int(tokens[2])
            maxval = int(tokens[3])
        except (UnicodeDecodeError, ValueError) as exc:
            raise MapError("invalid pgm header") from exc
        if magic not in ("P5", "P2"):
            raise MapError(f"unsupported pgm magic {magic!r}")
        if width <= 0 or height <= 0 or maxval <= 0:
            raise MapError("invalid pgm dimensions")
        if width * height > MAX_PIXELS:
            raise MapError("pgm too large to preview")
        return magic, width, height, maxval, fh.tell()


def pgm_to_png(path: Path, negate: bool = False) -> bytes:
    magic, width, height, maxval, offset = _read_pnm_header(path)
    count = width * height

    if magic == "P5":
        with path.open("rb") as fh:
            fh.seek(offset)
            raw = fh.read()
        if maxval < 256:
            if len(raw) < count:
                raise MapError("truncated pgm pixel data")
            if maxval == 255:
                pixels = bytes(raw[:count])
            else:
                scale = 255.0 / maxval
                pixels = bytes(
                    min(255, int(round(value * scale)))
                    for value in raw[:count]
                )
        else:
            if len(raw) < count * 2:
                raise MapError("truncated pgm pixel data")
            values = struct.unpack(f">{count}H", raw[:count * 2])
            scale = 255.0 / maxval
            pixels = bytes(
                min(255, int(round(value * scale))) for value in values
            )
    else:  # P2
        tokens: list[str] = []
        with path.open("r", encoding="ascii", errors="ignore") as fh:
            for line in fh:
                line = line.split("#", 1)[0]
                tokens.extend(line.split())
        if len(tokens) < 4 + count:
            raise MapError("truncated P2 pixel data")
        try:
            values = [int(item) for item in tokens[4:4 + count]]
        except ValueError as exc:
            raise MapError("invalid P2 pixel data") from exc
        scale = 255.0 / maxval
        pixels = bytes(
            min(255, int(round(value * scale))) for value in values
        )

    if negate:
        pixels = bytes(255 - value for value in pixels)
    return _encode_png_gray(width, height, pixels)


def occupancy_to_png(width: int, height: int, data: bytes) -> bytes:
    """Render a nav_msgs/OccupancyGrid data array as a grayscale PNG."""
    if width <= 0 or height <= 0 or width * height > MAX_PIXELS:
        raise MapError("invalid occupancy grid size")
    count = width * height
    if len(data) < count:
        raise MapError("truncated occupancy grid data")
    # int8 data arrives as unsigned bytes: 255 = unknown, 0..100 = occupancy.
    lut = bytearray([205] * 256)
    for value in range(101):
        lut[value] = 254 if value < 50 else 0
    pixels = data[:count].translate(bytes(lut))
    return _encode_png_gray(width, height, pixels)


def _encode_png_gray(width: int, height: int, pixels: bytes) -> bytes:
    raw = bytearray()
    stride = width
    for row in range(height):
        raw.append(0)  # filter type: none
        raw.extend(pixels[row * stride:(row + 1) * stride])

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return (
            struct.pack(">I", len(data)) + tag + data +
            struct.pack(">I", crc)
        )

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)
    idat = zlib.compress(bytes(raw), 6)
    return (
        PNG_SIG + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) +
        chunk(b"IEND", b"")
    )
