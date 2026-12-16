"""Create, build, inspect, audit, and export original CMR2-Rust stages.

Works both inside Blender (template / open / export) and with standalone Python 3
(build / sample-spec / generate-calls / review-f9).
"""

import argparse
import html
import json
import math
from pathlib import Path
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zlib


COLLECTIONS = {"terrain": "Terrain", "scenery": "Décor", "collision": "Collision"}
ROUTE = "Tracé SDK"
VERSION = 1
STAGE_SCHEMA_PATH = Path(__file__).resolve().parents[1] / "maps" / "schemas" / "stage.schema.json"


def _validate_schema_node(schema, value, path):
    if "const" in schema and value != schema["const"]:
        raise ValueError(f"{path}: attendu {schema['const']!r}, reçu {value!r}")
    if "enum" in schema and value not in schema["enum"]:
        raise ValueError(f"{path}: valeur {value!r} hors enum {schema['enum']!r}")
    expected_type = schema.get("type")
    if expected_type is not None:
        if expected_type == "boolean":
            ok = isinstance(value, bool)
        elif expected_type == "integer":
            ok = isinstance(value, int) and not isinstance(value, bool)
        elif expected_type == "number":
            ok = isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
        elif expected_type == "string":
            ok = isinstance(value, str)
        elif expected_type == "array":
            ok = isinstance(value, list)
        elif expected_type == "object":
            ok = isinstance(value, dict)
        else:
            ok = False
        if not ok:
            raise ValueError(f"{path}: type attendu '{expected_type}', reçu {type(value).__name__}")
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        if "minimum" in schema and value < schema["minimum"]:
            raise ValueError(f"{path}: {value} < minimum {schema['minimum']}")
        if "maximum" in schema and value > schema["maximum"]:
            raise ValueError(f"{path}: {value} > maximum {schema['maximum']}")
    if isinstance(value, str):
        if "minLength" in schema and len(value) < schema["minLength"]:
            raise ValueError(f"{path}: chaîne plus courte que minLength {schema['minLength']}")
        if "pattern" in schema and re.search(schema["pattern"], value) is None:
            raise ValueError(f"{path}: {value!r} ne correspond pas au motif {schema['pattern']!r}")
    if isinstance(value, list):
        if "minItems" in schema and len(value) < schema["minItems"]:
            raise ValueError(f"{path}: longueur {len(value)} < minItems {schema['minItems']}")
        if "maxItems" in schema and len(value) > schema["maxItems"]:
            raise ValueError(f"{path}: longueur {len(value)} > maxItems {schema['maxItems']}")
        if "items" in schema:
            for idx, item in enumerate(value):
                _validate_schema_node(schema["items"], item, f"{path}[{idx}]")
    if isinstance(value, dict):
        for req in schema.get("required", ()):
            if req not in value:
                raise ValueError(f"{path}: champ requis manquant '{req}'")
        props = schema.get("properties", {})
        deny_unknown = schema.get("additionalProperties") is False
        for key, val in value.items():
            if key in props:
                _validate_schema_node(props[key], val, f"{path}.{key}")
            elif deny_unknown:
                raise ValueError(f"{path}: champ inconnu '{key}'")


def validate_stage_schema(stage, schema_path=None):
    """Validate a stage.json dict against the shared maps/schemas/stage.schema.json."""
    path = Path(schema_path) if schema_path is not None else STAGE_SCHEMA_PATH
    schema = json.loads(path.read_text(encoding="utf-8"))
    _validate_schema_node(schema, stage, "stage")

SURFACE_IDS = {
    "asphalt": 256,
    "packed_snow": 257,
    "ice": 258,
    "snow_bank": 259,
    "snow_field": 260,
    "snow_scrub": 261,
    "rock": 262,
    "grainy_snow": 263,
    "shallow_water": 264,
    "mud": 265,
    "deep_water": 266,
    "gravel": 13,
    "grass": 21,
    "dirt": 26,
}

SURFACE_CALL_CODES = {
    256: 1,  # onto_tarmac
    257: 2,  # onto_snow
    263: 2,  # onto_snow
    13: 3,   # onto_gravel
    26: 3,   # onto_gravel
    265: 4,  # onto_mud
    258: 5,  # onto_ice
}

TURN_NAMES = {
    1: "6",
    2: "5",
    3: "4",
    4: "3",
    5: "2",
    6: "1",
    7: "épingle ouverte",
    8: "épingle",
    9: "tout droit",
}
TURN_BY_NAME = {
    "6": 1, "six": 1,
    "5": 2, "five": 2,
    "4": 3, "four": 3,
    "3": 4, "three": 4,
    "2": 5, "two": 5,
    "1": 6, "one": 6,
    "openhairpin": 7, "open_hairpin": 7,
    "hairpin": 8, "epingle": 8,
    "straight": 9,
}
DIR_BY_NAME = {"left": 1, "gauche": 1, "l": 1, "right": 2, "droite": 2, "r": 2}
DIST_TABLE = [
    (1, "et"),
    (2, "sur"),
    (3, "30"),
    (4, "50"),
    (5, "70"),
    (6, "100"),
    (7, "120"),
    (8, "150"),
    (9, "200"),
]
DIST_BY_VALUE = {
    "and": 1, "into": 2, 30: 3, 50: 4, 70: 5, 100: 6, 120: 7, 150: 8, 200: 9,
    "30": 3, "50": 4, "70": 5, "100": 6, "120": 7, "150": 8, "200": 9,
}
MOD_BY_NAME = {"tightens": 1, "serre": 1, "opens": 2, "ouvre": 2, "verylong": 3, "long": 3}
OBS_BY_NAME = {
    "caution": 1, "care": 2, "bridge": 3, "gate": 4, "logs": 5, "rocks": 6,
    "through": 7, "narrows": 8, "jump": 9, "crest": 10, "post": 11, "ditch": 12,
    "mud": 13, "jump_maybe": 14, "ruts": 15,
}


def resolve_surface(value):
    if isinstance(value, int):
        return value
    key = str(value).strip().lower()
    if key not in SURFACE_IDS:
        raise ValueError(f"Surface inconnue : {value}")
    return SURFACE_IDS[key]


# ---------------------------------------------------------------------------
# Pace notes (.cod bitfields matching src/frontend/codriver.rs)
# ---------------------------------------------------------------------------

def encode_call(
    turn=0,
    direction=0,
    distance=0,
    turn_modifier=0,
    height_modifier=0,
    obstacle=0,
    severity=0,
    surface=0,
):
    if isinstance(turn, str):
        turn = TURN_BY_NAME[turn.lower()]
    elif isinstance(turn, int) and 1 <= turn <= 6 and False:
        pass
    if isinstance(direction, str):
        direction = DIR_BY_NAME[direction.lower()]
    if isinstance(distance, str) or (isinstance(distance, int) and distance >= 30):
        distance = DIST_BY_VALUE.get(distance, DIST_BY_VALUE.get(str(distance), 0))
    if isinstance(turn_modifier, str):
        turn_modifier = MOD_BY_NAME[turn_modifier.lower()]
    if isinstance(obstacle, str):
        obstacle = OBS_BY_NAME[obstacle.lower()]
    return (
        (int(turn) & 15)
        | ((int(direction) & 3) << 4)
        | ((int(distance) & 15) << 6)
        | ((int(turn_modifier) & 7) << 12)
        | ((int(height_modifier) & 3) << 15)
        | ((int(obstacle) & 15) << 17)
        | ((int(severity) & 3) << 21)
        | ((int(surface) & 7) << 25)
    )


def decode_call(word):
    turn = word & 15
    direction = (word >> 4) & 3
    distance = (word >> 6) & 15
    turn_mod = (word >> 12) & 7
    height_mod = (word >> 15) & 3
    obstacle = (word >> 17) & 15
    severity = (word >> 21) & 3
    surface = (word >> 25) & 7
    parts = []
    dist_map = dict(DIST_TABLE)
    if distance in dist_map:
        parts.append(dist_map[distance])
    if direction in (1, 2):
        side = "Gauche" if direction == 1 else "Droite"
        parts.append(f"{side} {TURN_NAMES.get(turn, str(turn))}")
    elif turn == 9:
        parts.append("Tout droit")
    mod_names = {1: "serre", 2: "ouvre", 3: "très long"}
    if turn_mod in mod_names:
        parts.append(mod_names[turn_mod])
    if height_mod == 1:
        parts.append("sur")
    obs_names = {
        1: "attention", 2: "prudence", 3: "pont", 4: "portail", 8: "rétrécit",
        9: "bosse/saut", 10: "sommet", 12: "fossé", 13: "boue", 14: "saut ?",
    }
    if obstacle in obs_names:
        parts.append(obs_names[obstacle])
    if severity:
        parts.append("(!)")
    surf_names = {1: "sur asphalte", 2: "sur neige", 3: "sur gravier", 4: "sur boue", 5: "sur glace"}
    if surface in surf_names:
        parts.append(surf_names[surface])
    return " ".join(parts) if parts else f"0x{word:x}"


def _distance_code(gap_m):
    if gap_m < 18.0:
        return 2  # into
    if gap_m < 28.0:
        return 1  # and
    if gap_m < 42.0:
        return 3  # 30
    if gap_m < 62.0:
        return 4  # 50
    if gap_m < 85.0:
        return 5  # 70
    if gap_m < 112.0:
        return 6  # 100
    if gap_m < 138.0:
        return 7  # 120
    if gap_m < 175.0:
        return 8  # 150
    return 9  # 200


def _classify_turn(min_radius_m, total_angle_deg):
    if total_angle_deg < 16.0 or min_radius_m > 165.0:
        return 0
    if total_angle_deg >= 125.0 and min_radius_m <= 14.0:
        return 8  # hairpin
    if total_angle_deg >= 110.0 and min_radius_m <= 22.0:
        return 7  # openhairpin
    if min_radius_m <= 12.0:
        return 6  # one
    if min_radius_m <= 20.0:
        return 5  # two
    if min_radius_m <= 32.0:
        return 4  # three
    if min_radius_m <= 50.0:
        return 3  # four
    if min_radius_m <= 82.0:
        return 2  # five
    return 1  # six


def draft_pace_notes(points, surfaces=None, min_spacing_m=22.0):
    """Draft CMR2 pace notes from a 3D world polyline [(x, y, z), ...].

    Returns list of dicts: {node_index, station_m, call, label, radius_m, angle_deg}.
    """
    n = len(points)
    if n < 4:
        return []
    stations = [0.0]
    for i in range(1, n):
        dx = points[i][0] - points[i - 1][0]
        dz = points[i][2] - points[i - 1][2]
        stations.append(stations[-1] + math.hypot(dx, dz))

    # Signed heading change per vertex: positive = left (+X is left when heading +Z).
    curvatures = [0.0] * n
    angles = [0.0] * n
    grades = [0.0] * n
    for i in range(1, n - 1):
        ax, ay, az = points[i - 1]
        bx, by, bz = points[i]
        cx, cy, cz = points[i + 1]
        v1x, v1z = bx - ax, bz - az
        v2x, v2z = cx - bx, cz - bz
        l1 = math.hypot(v1x, v1z)
        l2 = math.hypot(v2x, v2z)
        if l1 < 1e-4 or l2 < 1e-4:
            continue
        # Left vector of v1 is (v1z, -v1x)
        dot = (v1x * v2x + v1z * v2z) / (l1 * l2)
        dot = max(-1.0, min(1.0, dot))
        left_dot = (v1z * v2x - v1x * v2z) / (l1 * l2)
        signed_rad = math.atan2(left_dot, dot)
        ds = 0.5 * (l1 + l2)
        angles[i] = signed_rad
        curvatures[i] = signed_rad / max(ds, 0.5)
        grades[i] = (cy - by) / l2 - (by - ay) / l1

    # Group contiguous curved runs
    notes = []
    i = 1
    last_end_s = 0.0
    last_call_s = -1e9
    while i < n - 1:
        if abs(curvatures[i]) < 0.0055:
            i += 1
            continue
        sign = 1 if curvatures[i] > 0 else -1
        start = i
        j = i
        while j < n - 1 and (
            curvatures[j] * sign > 0.004
            or (j + 1 < n - 1 and curvatures[j + 1] * sign > 0.006 and abs(curvatures[j]) < 0.004)
        ):
            j += 1
        end = j - 1
        total_rad = sum(angles[k] for k in range(start, end + 1)) * sign
        total_deg = math.degrees(total_rad)
        arc_m = max(stations[end] - stations[start], 1.0)
        peak_k = max(abs(curvatures[k]) for k in range(start, end + 1))
        min_radius = 1.0 / max(peak_k, 1e-5)
        turn = _classify_turn(min_radius, total_deg)
        if turn > 0 and stations[start] - last_call_s >= min_spacing_m:
            # Determine tightens / opens / verylong
            mid = (start + end) // 2
            k1 = max((abs(curvatures[k]) for k in range(start, mid + 1)), default=peak_k)
            k2 = max((abs(curvatures[k]) for k in range(mid, end + 1)), default=peak_k)
            turn_mod = 0
            if end - start >= 3 and k2 > k1 * 1.45 and turn >= 3:
                turn_mod = 1  # tightens
            elif end - start >= 3 and k1 > k2 * 1.45 and turn >= 3:
                turn_mod = 2  # opens
            elif arc_m > 55.0:
                turn_mod = 3  # verylong
            # Check for crest inside corner
            crest = any(grades[k] < -0.09 for k in range(max(1, start - 1), min(n - 1, end + 2)))
            gap = stations[start] - last_end_s
            dist_code = _distance_code(gap) if notes else 0
            direction = 1 if sign > 0 else 2
            word = encode_call(
                turn=turn,
                direction=direction,
                distance=dist_code,
                turn_modifier=turn_mod,
                height_modifier=1 if crest else 0,
                obstacle=10 if crest else 0,
            )
            notes.append({
                "node_index": start,
                "station_m": round(stations[start], 1),
                "call": word,
                "label": decode_call(word),
                "radius_m": round(min_radius, 1),
                "angle_deg": round(total_deg, 1),
            })
            last_end_s = stations[end]
            last_call_s = stations[start]
        i = j

    # Add standalone crests and surface changes when not already annotated nearby
    if surfaces and len(surfaces) == n:
        for k in range(1, n - 1):
            if surfaces[k] != surfaces[k - 1] and surfaces[k] in SURFACE_CALL_CODES:
                if all(abs(note["station_m"] - stations[k]) > 18.0 for note in notes):
                    word = encode_call(surface=SURFACE_CALL_CODES[surfaces[k]])
                    notes.append({
                        "node_index": k,
                        "station_m": round(stations[k], 1),
                        "call": word,
                        "label": decode_call(word),
                        "radius_m": 999.0,
                        "angle_deg": 0.0,
                    })
    notes.sort(key=lambda item: item["node_index"])
    return notes


# ---------------------------------------------------------------------------
# Procedural PNG generator (pure Python stdlib, zero external dependencies)
# ---------------------------------------------------------------------------

def _write_png(width, height, rgb_fn):
    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    rows = []
    for y in range(height):
        row = bytearray([0])
        for x in range(width):
            r, g, b = rgb_fn(x, y)
            row.extend((max(0, min(255, int(r))), max(0, min(255, int(g))), max(0, min(255, int(b)))))
        rows.append(bytes(row))
    raw = b"".join(rows)
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")


def _hash2(x, y, seed=0):
    v = (x * 374761393 + y * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    v = ((v ^ (v >> 13)) * 1274126177) & 0xFFFFFFFF
    return ((v ^ (v >> 16)) & 0xFF) / 255.0


def procedural_texture(name):
    """Generate a crisp 64x64 retro rally PNG texture."""
    w = h = 64
    if name == "asphalt":
        def px(x, y):
            n = _hash2(x, y, 1) * 26 + _hash2(x // 2, y // 2, 2) * 14
            base = 64 + n
            # Subtle tire wear bands
            u = x / w
            if 0.22 < u < 0.36 or 0.64 < u < 0.78:
                base -= 9
            if x < 2 or x >= w - 2:
                base += 28  # subtle edge line / weathered lip
            return (base, base + 1, base + 3)
        return _write_png(w, h, px)
    if name == "gravel":
        def px(x, y):
            n = _hash2(x, y, 11) * 44 + _hash2(x // 2, y // 2, 12) * 20
            return (126 + n * 0.7, 108 + n * 0.65, 86 + n * 0.55)
        return _write_png(w, h, px)
    if name == "grass":
        def px(x, y):
            n = _hash2(x, y, 21) * 32 + _hash2(x // 4, y // 4, 22) * 22
            return (56 + n * 0.55, 96 + n * 0.85, 42 + n * 0.4)
        return _write_png(w, h, px)
    if name == "dirt":
        def px(x, y):
            n = _hash2(x, y, 31) * 34 + _hash2(x // 3, y // 3, 32) * 18
            return (108 + n * 0.7, 84 + n * 0.6, 58 + n * 0.45)
        return _write_png(w, h, px)
    if name == "snow":
        def px(x, y):
            n = _hash2(x, y, 41) * 18 + _hash2(x // 3, y // 3, 42) * 12
            return (214 + n * 0.7, 220 + n * 0.7, 228 + n * 0.6)
        return _write_png(w, h, px)
    if name == "stone_wall":
        def px(x, y):
            row = y // 12
            off = (row % 2) * 10
            mortar = (y % 12 == 0) or ((x + off) % 20 == 0)
            if mortar:
                return (88, 84, 78)
            block = _hash2((x + off) // 20, row, 51)
            grain = _hash2(x, y, 52) * 20
            base = 112 + block * 44 + grain
            return (base + 4, base, base - 8)
        return _write_png(w, h, px)
    if name == "fence":
        def px(x, y):
            if 10 < y < 24 or 38 < y < 52:
                n = _hash2(x, y, 61) * 18
                return (145 + n, 118 + n * 0.8, 84 + n * 0.6)
            return (95, 76, 54)
        return _write_png(w, h, px)
    if name in ("chevron_left", "chevron_right"):
        flip = name == "chevron_left"
        def px(x, y):
            u = (w - 1 - x) if flip else x
            stripe = ((u - abs(y - h // 2)) // 14) % 2
            if y < 3 or y >= h - 3 or x < 3 or x >= w - 3:
                return (230, 230, 230)
            return (205, 28, 28) if stripe == 0 else (238, 238, 238)
        return _write_png(w, h, px)
    if name == "wood_pole":
        def px(x, y):
            n = _hash2(x // 2, y // 6, 71) * 26 + _hash2(x, y, 72) * 10
            return (92 + n, 74 + n * 0.8, 56 + n * 0.6)
        return _write_png(w, h, px)
    if name == "foliage":
        def px(x, y):
            n = _hash2(x, y, 81) * 34 + _hash2(x // 3, y // 3, 82) * 24
            return (34 + n * 0.5, 72 + n * 0.9, 32 + n * 0.45)
        return _write_png(w, h, px)
    if name == "plaster":
        def px(x, y):
            n = _hash2(x, y, 91) * 14 + _hash2(x // 4, y // 4, 92) * 14
            return (196 + n * 0.6, 186 + n * 0.55, 166 + n * 0.5)
        return _write_png(w, h, px)
    if name == "roof":
        def px(x, y):
            tile = 12 if (y % 8 < 2) else 0
            n = _hash2(x // 4, y // 8, 101) * 24
            return (142 + n - tile, 68 + n * 0.5 - tile, 48 + n * 0.4 - tile)
        return _write_png(w, h, px)
    raise ValueError(f"Texture procédurale inconnue : {name}")


# ---------------------------------------------------------------------------
# Declarative Stage Builder (stage-spec.json / GPX -> stage.json v1)
# ---------------------------------------------------------------------------

def load_gpx_points(gpx_path, smooth_passes=2):
    tree = ET.parse(gpx_path)
    root = tree.getroot()
    pts = []
    for elem in root.iter():
        if elem.tag.endswith("trkpt") or elem.tag.endswith("rtept"):
            lat = float(elem.attrib["lat"])
            lon = float(elem.attrib["lon"])
            ele = 0.0
            for child in elem:
                if child.tag.endswith("ele") and child.text:
                    ele = float(child.text)
            pts.append((lat, lon, ele))
    if len(pts) < 2:
        raise ValueError(f"{gpx_path} : moins de deux points GPX")
    lat0, lon0, ele0 = pts[0]
    cos_lat = math.cos(math.radians(lat0))
    m_per_deg = 111_320.0
    # Engine world axes: +Z forward (North), +X left (West -> -East), Y up.
    world = []
    for lat, lon, ele in pts:
        east = (lon - lon0) * m_per_deg * cos_lat
        north = (lat - lat0) * m_per_deg
        world.append([-east, ele - ele0, north])
    # Deduplicate points closer than 1 m
    cleaned = [world[0]]
    for p in world[1:]:
        if math.hypot(p[0] - cleaned[-1][0], p[2] - cleaned[-1][2]) >= 1.0:
            cleaned.append(p)
    # Gentle elevation smoothing to remove GPS jitter
    for _ in range(smooth_passes):
        ys = [p[1] for p in cleaned]
        for i in range(1, len(cleaned) - 1):
            cleaned[i][1] = 0.25 * ys[i - 1] + 0.5 * ys[i] + 0.25 * ys[i + 1]
    return cleaned


def _catmull_rom(p0, p1, p2, p3, t):
    t2 = t * t
    t3 = t2 * t
    return [
        0.5 * (
            (2.0 * p1[k])
            + (-p0[k] + p2[k]) * t
            + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
            + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3
        )
        for k in range(3)
    ]


def resample_centreline(control_points, step_m=4.0, smooth=True):
    if len(control_points) < 2:
        raise ValueError("Le tracé doit contenir au moins 2 points")
    dense = []
    if smooth and len(control_points) >= 3:
        n = len(control_points)
        for i in range(n - 1):
            p0 = control_points[max(0, i - 1)]
            p1 = control_points[i]
            p2 = control_points[i + 1]
            p3 = control_points[min(n - 1, i + 2)]
            span = math.hypot(p2[0] - p1[0], p2[2] - p1[2])
            subs = max(2, int(math.ceil(span / max(step_m * 0.25, 0.5))))
            for s in range(subs):
                dense.append(_catmull_rom(p0, p1, p2, p3, s / subs))
        dense.append(list(control_points[-1]))
    else:
        dense = [list(p) for p in control_points]

    # Arc-length resample at exact step_m
    cum = [0.0]
    for i in range(1, len(dense)):
        cum.append(cum[-1] + math.hypot(dense[i][0] - dense[i - 1][0], dense[i][2] - dense[i - 1][2]))
    total = cum[-1]
    count = max(3, int(round(total / step_m)))
    out_pts = []
    out_s = []
    j = 0
    for k in range(count + 1):
        target_s = total * (k / count)
        while j + 1 < len(cum) - 1 and cum[j + 1] < target_s:
            j += 1
        s0, s1 = cum[j], cum[j + 1]
        t = (target_s - s0) / (s1 - s0) if s1 > s0 else 0.0
        p = [dense[j][c] + (dense[j + 1][c] - dense[j][c]) * t for c in range(3)]
        out_pts.append(p)
        out_s.append(target_s)
    return out_pts, out_s


def _frame_at(points, index):
    a = points[max(0, index - 1)]
    b = points[min(len(points) - 1, index + 1)]
    fx, fz = b[0] - a[0], b[2] - a[2]
    fl = math.hypot(fx, fz)
    if fl < 1e-6:
        fx, fz = 0.0, 1.0
    else:
        fx, fz = fx / fl, fz / fl
    # +X is left when heading +Z (0, 1) -> left = (fz, -fx)
    lx, lz = fz, -fx
    return (fx, fz), (lx, lz)


def _roadside_profile(kind):
    """Returns 4 outward bands [(extra_offset_m, delta_y_m), ...] from the road edge."""
    profiles = {
        "flat": [(1.5, -0.05), (5.0, -0.10), (11.0, -0.15), (20.0, -0.20)],
        "bank": [(1.2, 0.05), (4.2, 2.0), (9.5, 4.0), (18.0, 5.4)],
        "steep_bank": [(1.0, 0.10), (3.4, 2.6), (8.0, 5.0), (16.0, 6.8)],
        "ditch": [(1.0, -0.08), (2.3, -0.42), (5.2, 0.75), (16.0, 1.9)],
        "drop": [(1.2, -0.06), (4.0, -1.6), (9.5, -4.6), (18.0, -8.5)],
        "meadow": [(1.6, -0.04), (5.5, 0.12), (11.0, 0.45), (20.0, 0.9)],
    }
    return profiles.get(kind, profiles["flat"])


def _tri_normal_y(a, b, c):
    ux, uz = b[0] - a[0], b[2] - a[2]
    vx, vz = c[0] - a[0], c[2] - a[2]
    return uz * vx - ux * vz


def _add_terrain_quad(verts, r0, r1, l1, l0, u0, u1, v0, v1):
    # Winding: (r0, r1, l1) and (r0, l1, l0) -> +Y normal
    a = [r0[0], r0[1], r0[2], u0, v0]
    b = [r1[0], r1[1], r1[2], u0, v1]
    c = [l1[0], l1[1], l1[2], u1, v1]
    d = [l0[0], l0[1], l0[2], u1, v0]
    if _tri_normal_y(a, b, c) > 1e-4:
        verts.extend([a, b, c])
    if _tri_normal_y(a, c, d) > 1e-4:
        verts.extend([a, c, d])


def _add_box(scenery_verts, collision_verts, center, fwd, left, length, width, height, u_scale=1.0, v_scale=1.0):
    """Axis-aligned box in the local (fwd, left, +Y) frame sitting on center.y."""
    hl, hw = length * 0.5, width * 0.5
    fx, fz = fwd
    lx, lz = left
    cx, cy, cz = center

    def pt(df, dl, dy):
        return [cx + fx * df + lx * dl, cy + dy, cz + fz * df + lz * dl]

    p = [
        pt(-hl, -hw, 0.0), pt(-hl, hw, 0.0), pt(hl, hw, 0.0), pt(hl, -hw, 0.0),
        pt(-hl, -hw, height), pt(-hl, hw, height), pt(hl, hw, height), pt(hl, -hw, height),
    ]
    faces = [
        (0, 1, 5, 4, min(1.0, width * u_scale), min(1.0, height * v_scale)),   # back
        (2, 3, 7, 6, min(1.0, width * u_scale), min(1.0, height * v_scale)),   # front
        (1, 2, 6, 5, min(1.0, length * u_scale), min(1.0, height * v_scale)),  # left
        (3, 0, 4, 7, min(1.0, length * u_scale), min(1.0, height * v_scale)),  # right
        (4, 5, 6, 7, min(1.0, width * u_scale), min(1.0, length * u_scale)),   # top
    ]
    for i0, i1, i2, i3, us, vs in faces:
        q = [
            [*p[i0], 0.0, vs], [*p[i1], us, vs], [*p[i2], us, 0.0],
            [*p[i0], 0.0, vs], [*p[i2], us, 0.0], [*p[i3], 0.0, 0.0],
        ]
        if scenery_verts is not None:
            scenery_verts.extend(q)
        if collision_verts is not None:
            collision_verts.extend([[v[0], v[1], v[2], 0.0, 0.0] for v in q])


def _surface_texture_name(surface_id):
    if surface_id == 256:
        return "asphalt"
    if surface_id in (257, 258, 259, 260, 261, 263):
        return "snow"
    if surface_id in (13,):
        return "gravel"
    if surface_id in (26, 265):
        return "dirt"
    return "grass"


def build_from_spec(spec_path, output_dir, engine=None, overwrite=False):
    spec_path = Path(spec_path).resolve()
    output_dir = Path(output_dir).resolve()
    if output_dir.exists():
        if not overwrite:
            raise FileExistsError(output_dir)
    spec = json.loads(spec_path.read_text(encoding="utf-8"))

    stage_id = spec["id"]
    stage_name = spec["name"]
    step_m = float(spec.get("sample_step_m", 4.0))
    default_width = float(spec.get("default_width_m", 5.8))
    default_surface = resolve_surface(spec.get("default_surface", "asphalt"))
    default_left = spec.get("default_left", "bank")
    default_right = spec.get("default_right", "meadow")
    shoulder_surface = resolve_surface(spec.get("shoulder_surface", "grass"))

    route_cfg = spec["route"]
    if "gpx" in route_cfg:
        gpx_path = (spec_path.parent / route_cfg["gpx"]).resolve()
        ctrl = load_gpx_points(gpx_path)
    else:
        ctrl = route_cfg["points"]
    smooth = bool(route_cfg.get("smooth", True))
    pts, stations = resample_centreline(ctrl, step_m=step_m, smooth=smooth)
    total_len = stations[-1]
    n = len(pts)

    # Extend terrain slightly before start (-12 m) and past finish (+16 m) so start/finish never hang on an edge.
    fwd0, _ = _frame_at(pts, 0)
    fwd_end, _ = _frame_at(pts, n - 1)
    pad_back = [[pts[0][0] - fwd0[0] * d, pts[0][1], pts[0][2] - fwd0[1] * d] for d in (12.0, 8.0, 4.0)]
    pad_fwd = [[pts[-1][0] + fwd_end[0] * d, pts[-1][1], pts[-1][2] + fwd_end[1] * d] for d in (4.0, 8.0, 12.0, 16.0)]
    mesh_pts = pad_back + pts + pad_fwd
    mesh_s = [-12.0, -8.0, -4.0] + stations + [total_len + d for d in (4.0, 8.0, 12.0, 16.0)]
    mn = len(mesh_pts)

    segments = spec.get("segments", [])

    def seg_params(s):
        s_clamped = max(0.0, min(total_len, s))
        width = default_width
        surface = default_surface
        camber = 0.0
        left_kind = default_left
        right_kind = default_right
        for seg in segments:
            if float(seg.get("from_m", -1e9)) <= s_clamped <= float(seg.get("to_m", 1e9)):
                if "width_m" in seg:
                    width = float(seg["width_m"])
                if "surface" in seg:
                    surface = resolve_surface(seg["surface"])
                if "camber_deg" in seg:
                    camber = float(seg["camber_deg"])
                if "left" in seg:
                    left_kind = seg["left"]
                if "right" in seg:
                    right_kind = seg["right"]
        return width, surface, camber, left_kind, right_kind

    # Compute local signed curvature along mesh_pts to prevent inner-hairpin ribbon folding.
    frames = [_frame_at(mesh_pts, i) for i in range(mn)]
    max_left_off = [1e6] * mn
    max_right_off = [1e6] * mn
    for i in range(1, mn - 1):
        f0 = frames[i - 1][0]
        f1 = frames[i + 1][0]
        dot = max(-1.0, min(1.0, f0[0] * f1[0] + f0[1] * f1[1]))
        left_dot = f0[1] * f1[0] - f0[0] * f1[1]
        dtheta = math.atan2(left_dot, dot)
        ds = max(mesh_s[i + 1] - mesh_s[i - 1], 0.5)
        k = dtheta / ds
        if k > 1e-4:
            max_left_off[i] = 0.72 / k
        elif k < -1e-4:
            max_right_off[i] = 0.72 / (-k)
    # Propagate tight-corner clamps to immediate neighbors so adjacent rings never cross
    for _ in range(2):
        ml = list(max_left_off)
        mr = list(max_right_off)
        for i in range(mn):
            lo = max(0, i - 1)
            hi = min(mn - 1, i + 1)
            max_left_off[i] = min(ml[lo], ml[i], ml[hi])
            max_right_off[i] = min(mr[lo], mr[i], mr[hi])

    # Precompute cross-section ribbons at every station (zero seams, zero overlaps!)
    road_rings = []
    left_rings = []
    right_rings = []
    ring_surfaces = []
    for i in range(mn):
        s = mesh_s[i]
        width, surface, camber_deg, left_kind, right_kind = seg_params(s)
        fwd, left = frames[i]
        ring_surfaces.append(surface)
        hw = width * 0.5
        tan_c = math.tan(math.radians(camber_deg))
        cx, cy, cz = mesh_pts[i]
        r_edge = [cx - left[0] * hw, cy - hw * tan_c, cz - left[1] * hw]
        c_pt = [cx, cy + 0.02, cz]
        l_edge = [cx + left[0] * hw, cy + hw * tan_c, cz + left[1] * hw]
        road_rings.append((r_edge, c_pt, l_edge, width))

        l_prof = _roadside_profile(left_kind)
        r_prof = _roadside_profile(right_kind)
        l_cap = max(1.0, max_left_off[i] - hw)
        r_cap = max(1.0, max_right_off[i] - hw)
        l_scale = min(1.0, l_cap / l_prof[-1][0])
        r_scale = min(1.0, r_cap / r_prof[-1][0])
        l_pts = [l_edge]
        for off, dy in l_prof:
            eo = off * l_scale
            l_pts.append([l_edge[0] + left[0] * eo, l_edge[1] + dy * l_scale, l_edge[2] + left[1] * eo])
        r_pts = [r_edge]
        for off, dy in r_prof:
            eo = off * r_scale
            r_pts.append([r_edge[0] - left[0] * eo, r_edge[1] + dy * r_scale, r_edge[2] - left[1] * eo])
        left_rings.append(l_pts)
        right_rings.append(r_pts)

    # Helper to sample exact terrain height at any (station_m, lateral_offset_m)
    def sample_ground(station_m, lateral_m):
        idx = 0
        for k in range(mn - 1):
            if mesh_s[k + 1] >= station_m:
                idx = k
                break
        else:
            idx = mn - 2
        s0, s1 = mesh_s[idx], mesh_s[idx + 1]
        t = max(0.0, min(1.0, (station_m - s0) / max(s1 - s0, 1e-4)))
        c0, c1 = mesh_pts[idx], mesh_pts[idx + 1]
        cx = c0[0] + (c1[0] - c0[0]) * t
        cy = c0[1] + (c1[1] - c0[1]) * t
        cz = c0[2] + (c1[2] - c0[2]) * t
        f0, l0 = frames[idx]
        f1, l1 = frames[idx + 1]
        fx, fz = f0[0] + (f1[0] - f0[0]) * t, f0[1] + (f1[1] - f0[1]) * t
        fl = math.hypot(fx, fz) or 1.0
        fwd = (fx / fl, fz / fl)
        left = (fwd[1], -fwd[0])
        width, _, camber_deg, left_kind, right_kind = seg_params(station_m)
        hw = width * 0.5
        tan_c = math.tan(math.radians(camber_deg))
        if abs(lateral_m) <= hw:
            y = cy + lateral_m * tan_c + 0.02 * (1.0 - abs(lateral_m) / max(hw, 0.1))
        else:
            extra = abs(lateral_m) - hw
            prof = _roadside_profile(left_kind if lateral_m > 0 else right_kind)
            base_y = cy + (hw if lateral_m > 0 else -hw) * tan_c
            prev_o, prev_dy = 0.0, 0.0
            dy = prof[-1][1]
            for off, pdy in prof:
                if extra <= off:
                    ft = (extra - prev_o) / max(off - prev_o, 1e-4)
                    dy = prev_dy + (pdy - prev_dy) * ft
                    break
                prev_o, prev_dy = off, pdy
            y = base_y + dy
        pos = [cx + left[0] * lateral_m, y, cz + left[1] * lateral_m]
        return pos, fwd, left, hw

    # Build terrain layers grouped by surface
    terrain_by_surface = {}
    shoulder_verts = []
    for i in range(mn - 1):
        surf = ring_surfaces[i]
        rverts = terrain_by_surface.setdefault(surf, [])
        r0, c0, l0, w0 = road_rings[i]
        r1, c1, l1, w1 = road_rings[i + 1]
        v0, v1 = mesh_s[i] * 0.25, mesh_s[i + 1] * 0.25
        _add_terrain_quad(rverts, r0, r1, c1, c0, 0.0, 0.5, v0, v1)
        _add_terrain_quad(rverts, c0, c1, l1, l0, 0.5, 1.0, v0, v1)

        # Left and right roadside strips (resample to common 4 bands)
        lp0, lp1 = left_rings[i], left_rings[i + 1]
        for k in range(min(len(lp0), len(lp1)) - 1):
            _add_terrain_quad(shoulder_verts, lp0[k], lp1[k], lp1[k + 1], lp0[k + 1], k * 0.5, (k + 1) * 0.5, v0, v1)
        rp0, rp1 = right_rings[i], right_rings[i + 1]
        for k in range(min(len(rp0), len(rp1)) - 1):
            _add_terrain_quad(shoulder_verts, rp0[k + 1], rp1[k + 1], rp1[k], rp0[k], (k + 1) * 0.5, k * 0.5, v0, v1)

    # Roadside items -> scenery + collision + utility_poles
    scenery_buckets = {}
    collision_verts = []
    pole_layers = []

    def bucket(tex_name):
        return scenery_buckets.setdefault(tex_name, [])

    pole_counter = 0
    for item in spec.get("roadside", []):
        kind = item["kind"]
        side_sign = 1.0 if str(item.get("side", "left")).lower() in ("left", "gauche", "l") else -1.0
        extra_off = float(item.get("offset_m", 1.5))

        if kind in ("wall", "fence"):
            from_m = float(item["from_m"])
            to_m = float(item["to_m"])
            height = float(item.get("height_m", 1.1 if kind == "wall" else 0.95))
            thickness = float(item.get("thickness_m", 0.45 if kind == "wall" else 0.16))
            tex = "stone_wall" if kind == "wall" else "fence"
            steps = max(1, int(math.ceil((to_m - from_m) / 4.0)))
            s_verts = bucket(tex)
            for k in range(steps):
                sa = from_m + (to_m - from_m) * (k / steps)
                sb = from_m + (to_m - from_m) * ((k + 1) / steps)
                sm = 0.5 * (sa + sb)
                _, _, _, hw = sample_ground(sm, 0.0)
                lat = side_sign * (hw + extra_off + thickness * 0.5)
                pa, fa, la, _ = sample_ground(sa, lat)
                pb, _, _, _ = sample_ground(sb, lat)
                seg_len = math.hypot(pb[0] - pa[0], pb[2] - pa[2])
                if seg_len < 0.1:
                    continue
                center = [0.5 * (pa[0] + pb[0]), min(pa[1], pb[1]) - 0.15, 0.5 * (pa[2] + pb[2])]
                fx, fz = (pb[0] - pa[0]) / seg_len, (pb[2] - pa[2]) / seg_len
                lx, lz = fz, -fx
                _add_box(s_verts, collision_verts, center, (fx, fz), (lx, lz), seg_len + 0.05, thickness, height + 0.15, 1.0 / max(seg_len, 1.0), 1.0 / max(height + 0.15, 0.5))

        elif kind == "chevron":
            st = float(item["station_m"])
            _, _, _, hw = sample_ground(st, 0.0)
            lat = side_sign * (hw + extra_off)
            pos, fwd, left, _ = sample_ground(st, lat)
            direction = str(item.get("direction", "right" if side_sign > 0 else "left")).lower()
            tex = "chevron_left" if direction in ("left", "gauche") else "chevron_right"
            # Post
            _add_box(bucket("wood_pole"), None, [pos[0], pos[1] - 0.1, pos[2]], fwd, left, 0.10, 0.10, 1.35)
            # Signboard facing oncoming traffic
            board_c = [pos[0], pos[1] + 0.85, pos[2]]
            _add_box(bucket(tex), None, board_c, fwd, left, 0.08, 1.35, 0.55, 1.0 / 1.35, 1.0 / 0.55)

        elif kind == "pole":
            pole_counter += 1
            st = float(item["station_m"])
            height = float(item.get("height_m", 7.2))
            _, _, _, hw = sample_ground(st, 0.0)
            lat = side_sign * (hw + extra_off)
            pos, fwd, left, _ = sample_ground(st, lat)
            p_verts = []
            _add_box(p_verts, None, [pos[0], pos[1] - 0.05, pos[2]], fwd, left, 0.24, 0.24, height)
            pole_layers.append({
                "name": f"Poteau_{pole_counter:03d}",
                "kind": "scenery",
                "image": "wood_pole.png",
                "utility_pole": f"pole-{pole_counter:03d}",
                "vertices": p_verts,
            })

        elif kind == "tree":
            st = float(item["station_m"])
            height = float(item.get("height_m", 7.5))
            _, _, _, hw = sample_ground(st, 0.0)
            lat = side_sign * (hw + extra_off)
            pos, fwd, left, _ = sample_ground(st, lat)
            trunk_h = height * 0.35
            _add_box(bucket("wood_pole"), collision_verts, [pos[0], pos[1] - 0.1, pos[2]], fwd, left, 0.34, 0.34, trunk_h + 0.1)
            crown_w = height * 0.42
            _add_box(bucket("foliage"), None, [pos[0], pos[1] + trunk_h * 0.85, pos[2]], fwd, left, crown_w, crown_w, height * 0.45, 0.5, 0.5)
            _add_box(bucket("foliage"), None, [pos[0], pos[1] + trunk_h * 0.85 + height * 0.35, pos[2]], fwd, left, crown_w * 0.62, crown_w * 0.62, height * 0.32, 0.5, 0.5)

        elif kind == "building":
            st = float(item["station_m"])
            bw = float(item.get("width_m", 6.5))
            bl = float(item.get("length_m", 11.0))
            bh = float(item.get("height_m", 4.8))
            _, _, _, hw = sample_ground(st, 0.0)
            lat = side_sign * (hw + extra_off + bw * 0.5)
            pos, fwd, left, _ = sample_ground(st, lat)
            _add_box(bucket("plaster"), collision_verts, [pos[0], pos[1] - 0.5, pos[2]], fwd, left, bl, bw, bh + 0.5, 0.25, 0.25)
            _add_box(bucket("roof"), None, [pos[0], pos[1] + bh, pos[2]], fwd, left, bl + 0.5, bw + 0.5, 1.2, 0.35, 0.35)

    # Build route nodes with splits + pace notes
    splits_m = [float(s) for s in spec.get("splits_m", [])]
    if not splits_m and total_len > 80.0:
        # Default: 1 split halfway if none specified
        splits_m = [total_len * 0.5]
    split_indices = set()
    for sm in splits_m:
        idx = min(range(1, n - 1), key=lambda k: abs(stations[k] - sm))
        split_indices.add(idx)
    split_indices.add(n - 1)  # Finish gate

    route_surfaces = [seg_params(s)[1] for s in stations]
    calls_by_idx = {}
    if spec.get("auto_calls", True):
        for note in draft_pace_notes(pts, surfaces=route_surfaces):
            if note["node_index"] > 0:
                calls_by_idx[note["node_index"]] = note["call"]
    for override in spec.get("calls", []):
        st = float(override["station_m"])
        idx = min(range(1, n - 1), key=lambda k: abs(stations[k] - st))
        if "word" in override:
            calls_by_idx[idx] = int(override["word"])
        else:
            calls_by_idx[idx] = encode_call(
                turn=override.get("turn", 0),
                direction=override.get("direction", 0),
                distance=override.get("distance", 0),
                turn_modifier=override.get("turn_modifier", 0),
                height_modifier=override.get("height_modifier", 0),
                obstacle=override.get("obstacle", 0),
                severity=override.get("severity", 0),
                surface=override.get("surface", 0),
            )

    route_nodes = []
    for i, p in enumerate(pts):
        node = {"position": [round(p[0], 4), round(p[1], 4), round(p[2], 4)]}
        if i in split_indices:
            node["split"] = True
        if i in calls_by_idx and i > 0:
            node["call"] = calls_by_idx[i]
        route_nodes.append(node)

    # Assemble manifest + textures
    textures_needed = set()
    layers = []
    for surf, verts in sorted(terrain_by_surface.items()):
        tex_key = _surface_texture_name(surf)
        tex_file = f"{tex_key}.png"
        textures_needed.add((tex_key, tex_file))
        layers.append({
            "name": f"Chaussee_{tex_key}_{surf}",
            "kind": "terrain",
            "surface": surf,
            "image": tex_file,
            "repeat": True,
            "vertices": verts,
        })
    if shoulder_verts:
        tex_key = _surface_texture_name(shoulder_surface)
        tex_file = f"{tex_key}.png"
        textures_needed.add((tex_key, tex_file))
        layers.append({
            "name": f"BasCotes_{tex_key}",
            "kind": "terrain",
            "surface": shoulder_surface,
            "image": tex_file,
            "repeat": True,
            "vertices": shoulder_verts,
        })
    for tex_key, verts in sorted(scenery_buckets.items()):
        if not verts:
            continue
        tex_file = f"{tex_key}.png"
        textures_needed.add((tex_key, tex_file))
        layers.append({
            "name": f"Decor_{tex_key}",
            "kind": "scenery",
            "image": tex_file,
            "vertices": verts,
        })
    if pole_layers:
        textures_needed.add(("wood_pole", "wood_pole.png"))
        layers.extend(pole_layers)
    if collision_verts:
        layers.append({
            "name": "Collisions_Decor",
            "kind": "collision",
            "vertices": collision_verts,
        })

    heading = math.atan2(fwd0[0], fwd0[1])
    manifest = {
        "version": VERSION,
        "id": stage_id,
        "name": stage_name,
        "start": [round(pts[0][0], 4), round(pts[0][1], 4), round(pts[0][2], 4)],
        "heading": round(heading, 6),
        "route": route_nodes,
        "layers": layers,
    }
    validate_stage_schema(manifest)

    output_dir.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output_dir.parent, prefix=".map-sdk-build-") as tmp:
        stage_dir = Path(tmp) / "stage"
        stage_dir.mkdir()
        custom_textures = spec.get("textures", {})
        for tex_key, tex_file in sorted(textures_needed):
            if tex_key in custom_textures:
                shutil.copyfile((spec_path.parent / custom_textures[tex_key]).resolve(), stage_dir / tex_file)
            else:
                (stage_dir / tex_file).write_bytes(procedural_texture(tex_key))
        (stage_dir / "stage.json").write_text(
            json.dumps(manifest, ensure_ascii=False, allow_nan=False, separators=(",", ":")),
            encoding="utf-8",
        )
        if engine and Path(engine).is_file():
            subprocess.run([str(engine), "--check-map", str(stage_dir)], check=True)
        if output_dir.exists():
            shutil.rmtree(output_dir)
        stage_dir.rename(output_dir)
    print(f"Spéciale générée : {output_dir} ({total_len:.0f} m, {len(calls_by_idx)} annonce(s), {pole_counter} poteau(x))")


def write_sample_spec(output_path):
    """Write a realistic ~480 m French-style tarmac rally stage spec (curves, crest, hairpin, walls, chevrons, poles)."""
    spec = {
        "id": "col-aveyron-demo",
        "name": "Col Aveyron (Démo SDK)",
        "sample_step_m": 4.0,
        "default_width_m": 5.6,
        "default_surface": "asphalt",
        "shoulder_surface": "grass",
        "default_left": "bank",
        "default_right": "drop",
        "route": {
            "smooth": True,
            "points": [
                [0.0, 0.0, 0.0],
                [0.0, 0.6, 35.0],
                [4.0, 2.2, 72.0],
                [24.0, 4.5, 108.0],
                [56.0, 6.8, 134.0],
                [88.0, 7.6, 162.0],
                [102.0, 6.2, 202.0],
                [92.0, 4.4, 242.0],
                [64.0, 3.6, 276.0],
                [44.0, 4.2, 312.0],
                [42.0, 5.2, 344.0],
                [62.0, 5.8, 358.0],
                [90.0, 5.4, 344.0],
                [122.0, 4.6, 318.0],
                [156.0, 4.0, 304.0],
                [196.0, 3.6, 304.0],
            ],
        },
        "segments": [
            {"from_m": 0, "to_m": 160, "width_m": 5.8, "camber_deg": 1.5, "left": "bank", "right": "meadow"},
            {"from_m": 160, "to_m": 320, "width_m": 5.2, "camber_deg": -2.0, "left": "ditch", "right": "drop"},
            {"from_m": 320, "to_m": 500, "width_m": 6.0, "camber_deg": 1.0, "left": "steep_bank", "right": "meadow"},
        ],
        "roadside": [
            {"kind": "wall", "from_m": 15, "to_m": 95, "side": "right", "offset_m": 1.4, "height_m": 1.05},
            {"kind": "building", "station_m": 58, "side": "right", "offset_m": 3.5, "width_m": 6.5, "length_m": 11.0, "height_m": 4.6},
            {"kind": "chevron", "station_m": 106, "side": "right", "offset_m": 1.1, "direction": "left"},
            {"kind": "chevron", "station_m": 212, "side": "left", "offset_m": 1.1, "direction": "right"},
            {"kind": "fence", "from_m": 175, "to_m": 295, "side": "right", "offset_m": 1.3, "height_m": 0.9},
            {"kind": "wall", "from_m": 330, "to_m": 415, "side": "left", "offset_m": 1.5, "height_m": 1.15},
            {"kind": "chevron", "station_m": 368, "side": "right", "offset_m": 1.1, "direction": "left"},
            {"kind": "chevron", "station_m": 376, "side": "right", "offset_m": 1.1, "direction": "left"},
            {"kind": "pole", "station_m": 40, "side": "left", "offset_m": 1.9, "height_m": 7.4},
            {"kind": "pole", "station_m": 140, "side": "left", "offset_m": 1.9, "height_m": 7.4},
            {"kind": "pole", "station_m": 260, "side": "left", "offset_m": 2.1, "height_m": 7.4},
            {"kind": "pole", "station_m": 430, "side": "left", "offset_m": 1.9, "height_m": 7.4},
            {"kind": "tree", "station_m": 82, "side": "left", "offset_m": 3.6, "height_m": 8.0},
            {"kind": "tree", "station_m": 128, "side": "right", "offset_m": 4.0, "height_m": 7.2},
            {"kind": "tree", "station_m": 240, "side": "left", "offset_m": 3.8, "height_m": 8.5},
            {"kind": "tree", "station_m": 318, "side": "right", "offset_m": 4.2, "height_m": 7.8},
            {"kind": "tree", "station_m": 445, "side": "right", "offset_m": 3.8, "height_m": 8.2},
            {"kind": "building", "station_m": 455, "side": "left", "offset_m": 4.0, "width_m": 7.0, "length_m": 12.0, "height_m": 5.0},
        ],
        "splits_m": [160, 320],
        "auto_calls": True,
    }
    output_path = Path(output_path).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(spec, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Spécification exemple créée : {output_path}")


def generate_calls_cli(stage_dir, apply_changes=False, engine=None, min_spacing_m=22.0):
    stage_dir = Path(stage_dir).resolve()
    manifest_path = stage_dir / "stage.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    pts = [node["position"] for node in manifest["route"]]
    notes = draft_pace_notes(pts, min_spacing_m=min_spacing_m)
    print(f"{manifest['name']} ({manifest['id']}) : {len(notes)} annonce(s) proposée(s)")
    for note in notes:
        print(
            f"  km {note['station_m'] / 1000.0:6.3f} ({note['station_m']:6.1f} m) "
            f"[R={note['radius_m']:5.1f} m, {note['angle_deg']:5.1f}°] -> "
            f"{note['label']} (0x{note['call']:x})"
        )
    if apply_changes:
        by_idx = {note["node_index"]: note["call"] for note in notes}
        for i, node in enumerate(manifest["route"]):
            if i in by_idx and i > 0:
                node["call"] = by_idx[i]
            else:
                node.pop("call", None)
        manifest_path.write_text(
            json.dumps(manifest, ensure_ascii=False, allow_nan=False, separators=(",", ":")),
            encoding="utf-8",
        )
        if engine and Path(engine).is_file():
            subprocess.run([str(engine), "--check-map", str(stage_dir)], check=True)
        print(f"Annonces écrites dans {manifest_path}")


def build_f9_review_page(f9_dir, output_html):
    """Build a self-contained HTML review page for F9 snaps with comment boxes + JSON export."""
    f9_dir = Path(f9_dir).resolve()
    output_html = Path(output_html).resolve()
    records = []
    for path in sorted(f9_dir.glob("f9-*.json")):
        records.append(json.loads(path.read_text(encoding="utf-8")))
    records.sort(key=lambda r: r.get("seq", 0))
    if not records:
        raise ValueError(f"Aucune capture f9-*.json trouvée dans {f9_dir}")

    def rel(filename):
        candidate = f9_dir / filename
        if not candidate.is_file():
            return None
        try:
            return str(candidate.relative_to(output_html.parent)).replace("\\", "/")
        except ValueError:
            return candidate.as_uri()

    cards = []
    for rec in records:
        seq = rec["seq"]
        now = rec["now"]
        st = now.get("station_m")
        lat = now.get("lateral_offset_m")
        side = now.get("side") or ""
        st_txt = f"km {st / 1000.0:.3f} ({st:.1f} m)" if st is not None else "hors tracé"
        lat_txt = f"{side} {abs(lat):.2f} m" if lat is not None else ""
        imgs = []
        for label, fname in [
            ("Instant F9", rec.get("now_png", "")),
            ("Vue −1 s", f"f9-{seq:03d}-minus1s.png"),
            ("Vue de dessus", f"f9-{seq:03d}-top.png"),
        ]:
            src = rel(fname) if fname else None
            if src:
                imgs.append(
                    f'<figure><img src="{html.escape(src)}"><figcaption>{html.escape(label)}</figcaption></figure>'
                )
        m1 = rec.get("minus_1s")
        m1_txt = ""
        if m1 and m1.get("station_m") is not None:
            m1_txt = f" · −1 s : {m1['station_m']:.1f} m ({m1['speed_kmh']:.0f} km/h)"
        cards.append(
            f"""<section class="snap" data-seq="{seq}" data-station="{st if st is not None else ''}">
  <h2>F9 #{seq:03d} — {html.escape(st_txt)} {html.escape(lat_txt)} · {now['speed_kmh']:.0f} km/h · surf {now['surface']}{html.escape(m1_txt)}</h2>
  <div class="imgs">{''.join(imgs)}</div>
  <textarea placeholder="Pourquoi as-tu appuyé sur F9 ici ? (bosse, marche, mur, panneau, dévers, décor...)"></textarea>
</section>"""
        )

    meta_json = json.dumps(records, ensure_ascii=False)
    page = f"""<!DOCTYPE html>
<html lang="fr"><head><meta charset="utf-8">
<title>Revue F9 — {html.escape(records[0].get('stage', ''))}</title>
<style>
body{{background:#111318;color:#e7eaf0;font-family:system-ui,sans-serif;margin:24px;max-width:1400px;}}
header{{display:flex;justify-content:space-between;align-items:center;gap:12px;margin-bottom:20px;}}
button{{background:#2f6feb;color:#fff;border:0;border-radius:6px;padding:10px 16px;font-weight:600;cursor:pointer;}}
button:hover{{background:#3b7cff;}}
.snap{{background:#191d26;border:1px solid #2a3040;border-radius:10px;padding:16px;margin-bottom:20px;}}
.snap h2{{margin:0 0 12px;font-size:16px;color:#9cc2ff;}}
.imgs{{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:10px;margin-bottom:12px;}}
figure{{margin:0;background:#10131a;border-radius:6px;overflow:hidden;}}
figure img{{width:100%;display:block;}}
figcaption{{padding:6px 10px;font-size:12px;color:#a8b2c4;}}
textarea{{width:100%;min-height:64px;background:#0e1117;color:#f0f3f8;border:1px solid #323a4d;border-radius:6px;padding:10px;box-sizing:border-box;font:inherit;}}
#status{{font-size:13px;color:#7ee787;margin-left:12px;}}
</style></head><body>
<header>
  <div><h1>Revue F9 — {html.escape(records[0].get('stage', ''))}</h1><p>{len(records)} capture(s) · {html.escape(str(f9_dir))}</p></div>
  <div><button onclick="exportNotes()">Copier &amp; télécharger les notes JSON</button><span id="status"></span></div>
</header>
{''.join(cards)}
<script>
const RECORDS = {meta_json};
function exportNotes() {{
  const out = RECORDS.map(r => {{
    const el = document.querySelector(`section[data-seq="${{r.seq}}"] textarea`);
    return {{ seq: r.seq, stage: r.stage, station_m: r.now.station_m, lateral_offset_m: r.now.lateral_offset_m,
              minus_1s_station_m: r.minus_1s ? r.minus_1s.station_m : null, position: r.now.position,
              note: el ? el.value.trim() : "" }};
  }});
  const text = JSON.stringify(out, null, 2);
  if (navigator.clipboard) navigator.clipboard.writeText(text).catch(() => {{}});
  const blob = new Blob([text], {{type: "application/json"}});
  const a = document.createElement("a");
  a.href = URL.createObjectURL(blob);
  a.download = "f9-notes.json";
  a.click();
  document.getElementById("status").textContent = "JSON copié et téléchargé !";
}}
</script></body></html>"""
    output_html.parent.mkdir(parents=True, exist_ok=True)
    output_html.write_text(page, encoding="utf-8")
    print(f"Page de revue F9 créée : {output_html} ({len(records)} capture(s))")


# ---------------------------------------------------------------------------
# Blender workflow (template / open / export)
# ---------------------------------------------------------------------------

def _require_blender():
    import bpy
    from mathutils import Vector
    return bpy, Vector


def blender_point(point):
    x, y, z = point
    return x, -z, y


def world_point(point):
    x, y, z = point
    return [x, z, -y]


def collection(name):
    bpy, _ = _require_blender()
    result = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(result)
    return result


def make_material(layer, folder):
    bpy, _ = _require_blender()
    name = layer["image"]
    if Path(name).name != name or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", name):
        raise ValueError(f"Nom de texture invalide : {name}")
    image = bpy.data.images.load(str(folder / name), check_existing=True)
    if not image.packed_file:
        image.pack()
    material = bpy.data.materials.new(layer["name"])
    material.use_nodes = True
    nodes = material.node_tree.nodes
    texture = nodes.new("ShaderNodeTexImage")
    texture.image = image
    texture.extension = "REPEAT" if layer.get("repeat", False) else "EXTEND"
    principled = next(node for node in nodes if node.type == "BSDF_PRINCIPLED")
    links = material.node_tree.links
    links.new(texture.outputs["Color"], principled.inputs["Base Color"])
    if layer["kind"] == "scenery":
        links.new(texture.outputs["Alpha"], principled.inputs["Alpha"])
    if layer["kind"] == "terrain":
        material["surface"] = layer["surface"]
    material["repeat"] = layer.get("repeat", False)
    nodes.active = texture
    return material


def make_mesh(layer, folder, group):
    bpy, _ = _require_blender()
    vertices = layer["vertices"]
    indices = {}
    coordinates = []
    loops = []
    for vertex in vertices:
        point = blender_point(vertex[:3])
        if point not in indices:
            indices[point] = len(coordinates)
            coordinates.append(point)
        loops.append(indices[point])
    faces = [tuple(loops[i:i + 3]) for i in range(0, len(loops), 3)]
    mesh = bpy.data.meshes.new(layer["name"])
    mesh.from_pydata(coordinates, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(layer["name"], mesh)
    group.objects.link(obj)
    if layer.get("utility_pole"):
        obj["utility_pole"] = layer["utility_pole"]
    if layer["kind"] == "collision":
        obj.display_type = "WIRE"
        obj.hide_render = True
        obj.hide_set(True)
    else:
        uv = mesh.uv_layers.new(name="UVMap")
        uv.uv.foreach_set("vector", [n for v in vertices for n in (v[3], 1.0 - v[4])])
        mesh.materials.append(make_material(layer, folder))


def marker(group, name, point, size):
    bpy, _ = _require_blender()
    obj = bpy.data.objects.new(name, None)
    group.objects.link(obj)
    obj.location = blender_point(point)
    obj.empty_display_size = size
    obj.hide_render = True
    return obj


def save_scene(stage, folder, output):
    bpy, Vector = _require_blender()
    if stage["version"] != VERSION:
        raise ValueError("Version SDK Map inconnue")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.name = stage["name"]
    scene["map_id"] = stage["id"]
    scene["map_name"] = stage["name"]
    scene.unit_settings.system = "METRIC"
    groups = {kind: collection(name) for kind, name in COLLECTIONS.items()}
    for layer in stage["layers"]:
        make_mesh(layer, folder, groups[layer["kind"]])
    group = collection(ROUTE)
    start = marker(group, "Grille", stage["start"], 2.4)
    start["grid"] = True
    start.empty_display_type = "SINGLE_ARROW"
    start.rotation_euler = (math.pi / 2, 0, stage["heading"])
    line = bpy.data.curves.new("Axe de la spéciale", "CURVE")
    line.dimensions = "3D"
    spline = line.splines.new("POLY")
    spline.points.add(len(stage["route"]) - 1)
    for i, (data, point) in enumerate(zip(stage["route"], spline.points)):
        label = "Arrivée" if i == len(stage["route"]) - 1 else (
            "Intermédiaire" if data.get("split") else "Point")
        obj = marker(group, f"{i:03d} {label}", data["position"], 0.8)
        obj["order"] = i
        if data.get("split"):
            obj["split"] = True
            obj.empty_display_type = "CUBE"
        if "call" in data:
            obj["call"] = data["call"]
        point.co = (*blender_point(data["position"]), 1.0)
    outline = bpy.data.objects.new("Axe à l’ouverture", line)
    group.objects.link(outline)
    outline.hide_select = True
    outline.hide_render = True
    outline.show_in_front = True
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                space = area.spaces.active
                region = space.region_3d
                region.view_location = Vector(blender_point(stage["start"]))
                region.view_distance = 52
                region.view_perspective = "ORTHO"
                space.clip_end = 15000
                space.shading.color_type = "TEXTURE"
    output.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(output))


def template(output):
    image = procedural_texture("asphalt")
    vertices = []
    for z in range(-12, 60, 8):
        a, b, c, d = [(-5, z), (-5, z + 8), (5, z + 8), (5, z)]
        vertices.extend([x, 0, z, x / 4, z / 4] for x, z in [a, b, c, a, c, d])
    stage = {
        "version": VERSION, "id": "ma-speciale", "name": "Ma spéciale",
        "start": [0, 0, 0], "heading": 0,
        "route": [
            {"position": [0, 0, 0]},
            {"position": [0, 0, 16], "split": True},
            {"position": [0, 0, 32]},
            {"position": [0, 0, 48], "split": True},
        ],
        "layers": [{
            "name": "Asphalte", "kind": "terrain", "image": "route.png",
            "repeat": True, "surface": 256, "vertices": vertices,
        }],
    }
    with tempfile.TemporaryDirectory() as temporary:
        folder = Path(temporary)
        (folder / "route.png").write_bytes(image)
        save_scene(stage, folder, output)


def export_image(material, folder, textures):
    bpy, _ = _require_blender()
    if not material or not material.use_nodes:
        raise ValueError("Matériau sans texture")
    nodes = [node for node in material.node_tree.nodes if node.type == "TEX_IMAGE" and node.image]
    if len(nodes) != 1:
        raise ValueError(f"{material.name} doit contenir une image de texture")
    image = nodes[0].image
    if image in textures:
        return textures[image]
    path = Path(bpy.path.abspath(image.filepath))
    data = image.packed_file.data if image.packed_file else path.read_bytes()
    if data.startswith(b"DDS "):
        extension = "dds"
    elif data.startswith(b"\x89PNG\r\n\x1a\n"):
        extension = "png"
    else:
        raise ValueError(f"{image.name} : utiliser une image PNG ou DDS enregistrée puis rechargée")
    filename = f"texture-{len(textures):03d}.{extension}"
    (folder / filename).write_bytes(data)
    textures[image] = filename
    return filename


def export_mesh(obj, kind, depsgraph, folder, textures):
    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    try:
        mesh.calc_loop_triangles()
        uv = mesh.uv_layers.active
        if kind != "collision" and uv is None:
            raise ValueError(f"{obj.name} : UV absents")
        by_material = {}
        pole = obj.get("utility_pole")
        if pole is not None:
            if kind != "scenery" or not isinstance(pole, str) or not pole.strip():
                raise ValueError(f"{obj.name} : utility_pole exige un identifiant texte sur un objet de décor")
        mirrored = evaluated.matrix_world.to_3x3().determinant() < 0.0
        for triangle in mesh.loop_triangles:
            index = -1 if kind == "collision" else triangle.material_index
            if index not in by_material:
                layer = {"name": f"{obj.name} [{index + 1}]", "kind": kind, "vertices": []}
                if pole is not None:
                    layer["utility_pole"] = pole
                if kind != "collision":
                    if index >= len(mesh.materials) or mesh.materials[index] is None:
                        raise ValueError(f"{obj.name} : matériau manquant")
                    material = mesh.materials[index]
                    layer["image"] = export_image(material, folder, textures)
                    if kind == "terrain":
                        if type(material.get("surface")) is not int:
                            raise ValueError(f"{material.name} : propriété entière surface manquante")
                        layer["surface"] = material["surface"]
                        layer["repeat"] = bool(material.get("repeat", False))
                by_material[index] = layer
            layer = by_material[index]
            loop_order = (0, 2, 1) if mirrored else (0, 1, 2)
            for i in loop_order:
                point = evaluated.matrix_world @ mesh.vertices[triangle.vertices[i]].co
                u, v = uv.uv[triangle.loops[i]].vector if uv is not None else (0, 1)
                layer["vertices"].append([*world_point(point), u, 1 - v])
        if not by_material:
            raise ValueError(f"{obj.name} : aucun triangle exportable")
        return list(by_material.values())
    finally:
        evaluated.to_mesh_clear()


def read_route():
    bpy, Vector = _require_blender()
    group = bpy.data.collections.get(ROUTE)
    if group is None:
        raise ValueError(f"Collection {ROUTE} absente")
    grids = [obj for obj in group.all_objects if obj.type == "EMPTY" and obj.get("grid")]
    if len(grids) != 1:
        raise ValueError("Le tracé doit posséder exactement une grille")
    grid = grids[0]
    axis = grid.matrix_world.to_3x3() @ Vector((0, 0, 1))
    if axis.xy.length < 0.01:
        raise ValueError("La flèche de la grille doit pointer le long de la chaussée")
    heading = math.atan2(axis.x, -axis.y)
    nodes = sorted(
        (obj for obj in group.all_objects if obj.type == "EMPTY" and obj != grid),
        key=lambda obj: obj.get("order", -1),
    )
    if [obj.get("order") for obj in nodes] != list(range(len(nodes))):
        raise ValueError("Les repères doivent avoir un ordre entier unique et continu à partir de 0")
    route = []
    for obj in nodes:
        point = {"position": world_point(obj.matrix_world.translation), "split": bool(obj.get("split"))}
        if "call" in obj:
            point["call"] = obj["call"]
        route.append(point)
    return world_point(grid.matrix_world.translation), heading, route


def export(output, engine):
    bpy, _ = _require_blender()
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    start, heading, route = read_route()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    with tempfile.TemporaryDirectory(dir=output.parent, prefix=".map-sdk-") as temporary:
        folder = Path(temporary) / "stage"
        folder.mkdir()
        textures = {}
        layers = []
        seen = set()
        for kind, name in COLLECTIONS.items():
            group = bpy.data.collections.get(name)
            if not group:
                continue
            for obj in group.all_objects:
                if obj.type != "MESH":
                    continue
                if obj in seen:
                    raise ValueError(f"{obj.name} appartient à plusieurs collections SDK")
                seen.add(obj)
                layers.extend(export_mesh(obj, kind, depsgraph, folder, textures))
        stage = {
            "version": VERSION, "id": scene["map_id"], "name": scene["map_name"],
            "start": start, "heading": heading, "route": route, "layers": layers,
        }
        validate_stage_schema(stage)
        with (folder / "stage.json").open("w", encoding="utf-8") as file:
            json.dump(stage, file, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        subprocess.run([str(engine), "--check-map", str(folder)], check=True)
        folder.rename(output)
    print(f"Dossier SDK Map créé : {output}")


def main():
    default_engine = Path(__file__).resolve().parents[1] / "target" / "release" / "cmr2-import.exe"
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)

    actions.add_parser("template").add_argument("blend", type=Path)

    opening = actions.add_parser("open")
    opening.add_argument("folder", type=Path)
    opening.add_argument("blend", type=Path)

    exporting = actions.add_parser("export")
    exporting.add_argument("folder", type=Path)
    exporting.add_argument("--engine", type=Path, default=default_engine)

    building = actions.add_parser("build")
    building.add_argument("spec", type=Path)
    building.add_argument("folder", type=Path)
    building.add_argument("--engine", type=Path, default=default_engine)
    building.add_argument("--overwrite", action="store_true")

    actions.add_parser("sample-spec").add_argument("spec", type=Path)

    calls = actions.add_parser("generate-calls")
    calls.add_argument("folder", type=Path)
    calls.add_argument("--apply", action="store_true")
    calls.add_argument("--min-spacing", type=float, default=22.0)
    calls.add_argument("--engine", type=Path, default=default_engine)

    f9 = actions.add_parser("review-f9")
    f9.add_argument("f9_dir", type=Path)
    f9.add_argument("output_html", type=Path)

    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    args = parser.parse_args(argv)

    if args.action in ("template", "open") and args.blend.exists():
        raise FileExistsError(args.blend)
    if args.action == "open":
        folder = args.folder.resolve()
        with (folder / "stage.json").open(encoding="utf-8") as file:
            save_scene(json.load(file), folder, args.blend.resolve())
    elif args.action == "template":
        template(args.blend.resolve())
    elif args.action == "export":
        export(args.folder.resolve(), args.engine.resolve())
    elif args.action == "build":
        build_from_spec(args.spec, args.folder, engine=args.engine, overwrite=args.overwrite)
    elif args.action == "sample-spec":
        write_sample_spec(args.spec)
    elif args.action == "generate-calls":
        generate_calls_cli(args.folder, apply_changes=args.apply, engine=args.engine, min_spacing_m=args.min_spacing)
    elif args.action == "review-f9":
        build_f9_review_page(args.f9_dir, args.output_html)


if __name__ == "__main__":
    main()
