"""Unit tests (stdlib only, no Blender required) for tools/map_sdk.py."""

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

TOOLS_DIR = Path(__file__).resolve().parents[1]
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import map_sdk  # noqa: E402


class MapSdkTests(unittest.TestCase):
    def test_resolve_surface_names_and_ids(self):
        self.assertEqual(map_sdk.resolve_surface("asphalt"), 256)
        self.assertEqual(map_sdk.resolve_surface("Gravel"), 13)
        self.assertEqual(map_sdk.resolve_surface("grass"), 21)
        self.assertEqual(map_sdk.resolve_surface(21), 21)
        with self.assertRaises(ValueError):
            map_sdk.resolve_surface("lava_unknown")

    def test_encode_decode_call_round_trip(self):
        word = map_sdk.encode_call(
            turn="3",
            direction="left",
            distance=100,
            turn_modifier="tightens",
            height_modifier=1,
            obstacle="bridge",
            severity=1,
            surface=3,
        )
        decoded = map_sdk.decode_call(word)
        self.assertIsInstance(decoded, str)
        self.assertIn("3", decoded)
        self.assertIn("Gauche", decoded)
        self.assertIn("100", decoded)

    def test_distance_code_and_classify_turn(self):
        self.assertGreaterEqual(map_sdk._distance_code(20.0), 1)
        self.assertGreater(map_sdk._distance_code(150.0), map_sdk._distance_code(30.0))
        self.assertGreaterEqual(map_sdk._classify_turn(15.0, 150.0), 7)  # hairpin
        self.assertLessEqual(map_sdk._classify_turn(90.0, 25.0), 3)      # fast corner

    def test_draft_pace_notes_detects_corners(self):
        # Straight 80 m then sharp 90-deg turn right then straight 80 m
        pts = [(0.0, 0.0, float(z)) for z in range(0, 84, 4)]
        cx, cz, r = -20.0, 80.0, 20.0
        for deg in range(10, 100, 10):
            rad = math.radians(deg)
            pts.append((cx + r * math.cos(rad), 0.0, cz + r * math.sin(rad)))
        last_x, _, last_z = pts[-1]
        for k in range(1, 21):
            pts.append((last_x - k * 4.0, 0.0, last_z))
        notes = map_sdk.draft_pace_notes(pts, surfaces=[13] * len(pts))
        self.assertGreaterEqual(len(notes), 1)
        self.assertTrue(all(n["call"] > 0 for n in notes))

    def test_resample_centreline_and_terrain_quad(self):
        ctrl = [
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 30.0),
            (10.0, 1.0, 60.0),
            (25.0, 2.0, 90.0),
        ]
        pts, stations = map_sdk.resample_centreline(ctrl, step_m=5.0, smooth=True)
        self.assertGreater(len(pts), 10)
        self.assertEqual(len(pts), len(stations))
        verts = []
        map_sdk._add_terrain_quad(
            verts,
            (-5.0, 0.0, 0.0),
            (-5.0, 0.0, 8.0),
            (5.0, 0.0, 8.0),
            (5.0, 0.0, 0.0),
            0.0, 1.0, 0.0, 1.0,
        )
        self.assertEqual(len(verts), 6)
        self.assertGreater(map_sdk._tri_normal_y(verts[0], verts[1], verts[2]), 0.0)

    def test_blender_world_point_round_trip(self):
        world = [3.5, 1.25, -42.0]
        bl = map_sdk.blender_point(world)
        back = map_sdk.world_point(bl)
        for a, b in zip(world, back):
            self.assertAlmostEqual(a, b, places=6)

    def test_procedural_texture_is_valid_png(self):
        for name in ("asphalt", "gravel", "grass", "chevron_left", "chevron_right"):
            data = map_sdk.procedural_texture(name)
            self.assertTrue(data.startswith(b"\x89PNG\r\n\x1a\n"), f"{name} not PNG")
            self.assertGreater(len(data), 100)

    def test_sample_spec_build_validates_against_shared_schema(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            spec_path = tmp_path / "spec.json"
            stage_dir = tmp_path / "stage_out"
            map_sdk.write_sample_spec(spec_path)
            map_sdk.build_from_spec(spec_path, stage_dir, engine=None, overwrite=True)
            stage_json = stage_dir / "stage.json"
            self.assertTrue(stage_json.is_file())
            manifest = json.loads(stage_json.read_text(encoding="utf-8"))
            map_sdk.validate_stage_schema(manifest)
            self.assertEqual(manifest["version"], 1)
            self.assertGreaterEqual(len(manifest["route"]), 3)
            self.assertTrue(any(l["kind"] == "terrain" for l in manifest["layers"]))

    def test_validate_stage_schema_rejects_invalid_manifests(self):
        valid = {
            "version": 1,
            "id": "test-stage",
            "name": "Test Stage",
            "start": [0.0, 0.0, 0.0],
            "heading": 0.0,
            "route": [
                {"position": [0.0, 0.0, 0.0]},
                {"position": [0.0, 0.0, 20.0]},
                {"position": [0.0, 0.0, 40.0], "split": True},
            ],
            "layers": [
                {
                    "name": "Road",
                    "kind": "terrain",
                    "surface": 13,
                    "image": "road.png",
                    "repeat": True,
                    "vertices": [
                        [0.0, 0.0, 0.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0, 1.0],
                        [1.0, 0.0, 1.0, 1.0, 1.0],
                    ],
                }
            ],
        }
        map_sdk.validate_stage_schema(valid)

        bad_extra = dict(valid, extra_key=123)
        with self.assertRaises(ValueError):
            map_sdk.validate_stage_schema(bad_extra)

        bad_ver = dict(valid, version=2)
        with self.assertRaises(ValueError):
            map_sdk.validate_stage_schema(bad_ver)

        bad_kind = json.loads(json.dumps(valid))
        bad_kind["layers"][0]["kind"] = "invalid_kind"
        with self.assertRaises(ValueError):
            map_sdk.validate_stage_schema(bad_kind)

        bad_route = dict(valid, route=valid["route"][:2])
        with self.assertRaises(ValueError):
            map_sdk.validate_stage_schema(bad_route)

    def test_build_f9_review_page_generates_html(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            f9_dir = tmp_path / "f9"
            f9_dir.mkdir()
            rec = {
                "seq": 1,
                "stage": "test-stage",
                "run": 1,
                "now_png": "f9-001-now.png",
                "now": {
                    "sim_s": 12.5,
                    "position": [0.0, 0.0, 100.0],
                    "heading_rad": 0.0,
                    "speed_kmh": 85.0,
                    "surface": 13,
                    "station_m": 100.0,
                    "lateral_offset_m": 0.25,
                    "side": "left",
                    "camera_eye": [0.0, 2.0, 95.0],
                    "camera_target": [0.0, 1.0, 110.0],
                },
            }
            (f9_dir / "f9-001.json").write_text(json.dumps(rec), encoding="utf-8")
            out_html = tmp_path / "index.html"
            map_sdk.build_f9_review_page(f9_dir, out_html)
            html_text = out_html.read_text(encoding="utf-8")
            self.assertIn("F9 #001", html_text)
            self.assertIn("f9-001-now.png", html_text)


if __name__ == "__main__":
    unittest.main()
