"""Unit tests (stdlib only) for _atlas_common, prepare_celestial_assets, and car JSON schemas."""

import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parents[1]
ROOT_DIR = TOOLS_DIR.parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import _atlas_common  # noqa: E402
import prepare_celestial_assets  # noqa: E402


class AtlasCommonTests(unittest.TestCase):
    def test_tile_uv_and_clamp_and_noise(self):
        u0, v0, u1, v1 = _atlas_common.tile_uv(1, 2, pad=0.015)
        self.assertAlmostEqual(u0, 0.265)
        self.assertAlmostEqual(u1, 0.485)
        self.assertAlmostEqual(v0, 0.515)
        self.assertAlmostEqual(v1, 0.735)
        self.assertEqual(_atlas_common.clamp_u8(-10), 0)
        self.assertEqual(_atlas_common.clamp_u8(300), 255)
        self.assertEqual(_atlas_common.clamp_u8(127.6), 128)
        n = _atlas_common.noise(17, 42)
        self.assertGreaterEqual(n, -0.5)
        self.assertLessEqual(n, 0.5)

    def test_atlas_buffer_writes_valid_png(self):
        atlas = _atlas_common.AtlasBuffer(size=64, tile=16)
        atlas.fill_tile(0, 3, lambda x, y: (200, 100, 50))
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "atlas.png"
            atlas.write_png(out)
            raw = out.read_bytes()
            self.assertTrue(raw.startswith(b"\x89PNG\r\n\x1a\n"))
            # Parse IHDR width/height
            w, h = struct.unpack(">II", raw[16:24])
            self.assertEqual((w, h), (64, 64))


class CelestialAssetsTests(unittest.TestCase):
    def test_parse_hms_and_dms(self):
        self.assertAlmostEqual(prepare_celestial_assets.parse_hms("06h 45m 08.9s"), 101.287083, places=4)
        self.assertAlmostEqual(prepare_celestial_assets.parse_dms("-16° 42' 58\""), -16.716111, places=4)
        self.assertAlmostEqual(prepare_celestial_assets.parse_dms("+89:15:51"), 89.264167, places=4)

    def test_verify_sha256_accepts_match_and_rejects_mismatch(self):
        data = b"cmr2-rust-test"
        expected = "57f57f"
        with self.assertRaises(RuntimeError):
            prepare_celestial_assets.verify_sha256(data, expected, "test")
        import hashlib
        digest = hashlib.sha256(data).hexdigest()
        self.assertEqual(prepare_celestial_assets.verify_sha256(data, digest, "test"), digest)

    def test_verify_baked_assets_in_repo(self):
        verified = prepare_celestial_assets.verify_baked_assets(ROOT_DIR / "data")
        self.assertEqual(
            set(verified.keys()),
            {"stars_bsc5.bin", "moon_albedo.jpg", "milky_way_gal.jpg"},
        )


class CarSchemasTests(unittest.TestCase):
    def test_car_and_suspension_schemas_are_valid_json_and_match_repo_cars(self):
        car_schema = json.loads((ROOT_DIR / "cars/schemas/car.schema.json").read_text(encoding="utf-8"))
        susp_schema = json.loads((ROOT_DIR / "cars/schemas/suspension.schema.json").read_text(encoding="utf-8"))
        self.assertEqual(car_schema["type"], "object")
        self.assertEqual(susp_schema["type"], "object")
        for rel in ("cars/mini/car.json", "cars/stratos/car.json"):
            doc = json.loads((ROOT_DIR / rel).read_text(encoding="utf-8"))
            for req in car_schema["required"]:
                self.assertIn(req, doc, f"{rel} missing {req}")
        for rel in ("cars/mini/suspension.json", "cars/stratos/suspension.json", "cars/206/suspension.json"):
            doc = json.loads((ROOT_DIR / rel).read_text(encoding="utf-8"))
            for req in susp_schema["required"]:
                self.assertIn(req, doc, f"{rel} missing {req}")


if __name__ == "__main__":
    unittest.main()
