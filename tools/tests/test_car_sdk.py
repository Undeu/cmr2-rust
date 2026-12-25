"""Unit tests (stdlib only) for car_sdk profile stripping without requiring Blender/bpy."""

import ast
from pathlib import Path
import unittest

TOOLS_DIR = Path(__file__).resolve().parents[1]
CAR_SDK_PATH = TOOLS_DIR / "car_sdk.py"


def _load_strip_fields():
    tree = ast.parse(CAR_SDK_PATH.read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "CUSTOM_CAR_STRIP_FIELDS":
                    return set(ast.literal_eval(node.value))
    raise AssertionError("CUSTOM_CAR_STRIP_FIELDS constant not found in tools/car_sdk.py")


class CarSdkTests(unittest.TestCase):
    def test_custom_car_strip_fields_cover_car_specific_fields(self):
        fields = _load_strip_fields()
        required = {
            "body_visual_offset_m",
            "rear_fender_visual_lift_m",
            "underbody_points_z_m",
            "wheel_variants",
            "tarmac_suspension",
            "tarmac_front_differential",
            "tarmac_rear_differential",
            "tarmac_transmission",
            "cockpit_filter",
            "center_mirror_offset_m",
            "damage",
            "panels",
            "cockpit_stem",
            "installed_exhaust",
        }
        self.assertTrue(required.issubset(fields), f"Missing strip fields: {required - fields}")


if __name__ == "__main__":
    unittest.main()
