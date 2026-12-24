"""Unit tests for map discovery and PGM -> PNG previews (no ROS required)."""

from __future__ import annotations

import struct
import tempfile
import unittest
from pathlib import Path

from navbot_agent.maps import MapIndex, pgm_to_png

PNG_SIG = b"\x89PNG\r\n\x1a\n"


def _write_p5(path: Path, width: int, height: int, values: list[int]) -> None:
    path.write_bytes(
        f"P5\n{width} {height}\n255\n".encode() + bytes(values))


def _write_p2(path: Path, width: int, height: int, values: list[int]) -> None:
    body = " ".join(str(value) for value in values)
    path.write_text(f"P2\n# comment\n{width} {height}\n255\n{body}\n")


def _png_size(data: bytes) -> tuple[int, int]:
    return struct.unpack(">II", data[16:24])


class MapIndexTest(unittest.TestCase):
    def test_list_and_preview(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "maps"
            root.mkdir()
            _write_p5(root / "a.pgm", 2, 2, [0, 205, 254, 100])
            (root / "a.yaml").write_text(
                "image: a.pgm\n"
                "resolution: 0.05\n"
                "origin: [-1.0, -2.0, 0.0]\n"
                "negate: 0\n"
                "occupied_thresh: 0.65\n"
                "free_thresh: 0.196\n"
            )
            index = MapIndex(root, Path(tmp) / "cache")

            entries = index.list()
            self.assertEqual(len(entries), 1)
            entry = entries[0]
            self.assertEqual(entry.name, "a")
            self.assertEqual((entry.width, entry.height), (2, 2))
            self.assertEqual(entry.resolution, 0.05)
            self.assertEqual(entry.origin, [-1.0, -2.0, 0.0])
            self.assertTrue(entry.preview_available)

            info = entry.to_dict()
            self.assertEqual(
                info["preview_url"], "/api/v1/maps/a/preview.png")

            png, etag = index.preview_png(entry)
            self.assertTrue(png.startswith(PNG_SIG))
            self.assertEqual(_png_size(png), (2, 2))
            self.assertTrue(etag)
            self.assertEqual(index.get("a"), entry)
            self.assertEqual(index.get("a.yaml"), entry)

    def test_nested_map_name(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "maps").mkdir()
            _write_p5(root / "maps" / "floor1.pgm", 3, 1, [0, 205, 254])
            (root / "maps" / "floor1.yaml").write_text(
                "image: floor1.pgm\nresolution: 0.1\norigin: [0, 0, 0]\n")
            index = MapIndex(root, Path(tmp) / "cache")
            entry = index.get("maps/floor1")
            self.assertIsNotNone(entry)
            self.assertEqual(entry.name, "maps/floor1")

    def test_path_traversal_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "maps"
            root.mkdir()
            _write_p5(root / "a.pgm", 1, 1, [0])
            (root / "a.yaml").write_text("image: a.pgm\n")
            index = MapIndex(root, Path(tmp) / "cache")
            self.assertIsNone(index.get("../a"))
            self.assertIsNone(index.get("/etc/passwd"))
            self.assertIsNone(index.get("missing"))

    def test_p2_input(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pgm = Path(tmp) / "b.pgm"
            _write_p2(pgm, 3, 1, [0, 205, 254])
            png = pgm_to_png(pgm)
            self.assertTrue(png.startswith(PNG_SIG))
            self.assertEqual(_png_size(png), (3, 1))

    def test_negate(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pgm = Path(tmp) / "c.pgm"
            _write_p5(pgm, 1, 1, [0])
            normal = pgm_to_png(pgm, negate=False)
            inverted = pgm_to_png(pgm, negate=True)
            self.assertNotEqual(normal, inverted)


if __name__ == "__main__":
    unittest.main()
