"""Build an authentic 2000-era Peugeot 206 WRC interior, Matter rollcage,
and cockpit steering wheel inside peugeot-206-sdk.blend (CMR2 DA & poly budget).

Usage:
  blender --factory-startup -b target/exports/car-sdk/peugeot-206-sdk.blend \
    --python-exit-code 1 --python tools/build_206_interior.py -- \
    [--renders <output_dir>]
"""

import argparse
import math
from pathlib import Path
import sys
import tempfile

import bmesh
import bpy
from mathutils import Matrix, Vector

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from _atlas_common import (  # noqa: E402
    ATLAS_SIZE,
    TILE,
    AtlasBuffer,
    add_box,
    add_tube,
    clamp_u8 as _clamp_u8,
    make_packed_atlas_material,
    noise as _noise,
    set_face_uv as _set_face_uv,
    tile_uv,
)


# Named atlas tiles (col, row from bottom):
UV_WHITE_SHELL = tile_uv(0, 3)   # Factory Matter white/silver-grey welded shell
UV_CAGE_WHITE = tile_uv(1, 3)    # Pure Rally White Matter rollcage tubes
UV_CAGE_FOAM = tile_uv(2, 3)     # Black FIA rollcage foam padding
UV_ALCANTARA = tile_uv(3, 3)     # Flocked dark charcoal 206 WRC dashboard

UV_CARBON = tile_uv(0, 2)        # Woven dark carbon fiber (console, door cards)
UV_MARELLI = tile_uv(1, 2)       # Magneti Marelli digital dash + shift LEDs
UV_SWITCHES = tile_uv(2, 2)      # Center switch panel + breakers + extinguisher pull
UV_TRIPMASTER = tile_uv(3, 2)    # Co-driver Terratrip / Coralba rally computer

UV_SEAT_DARK = tile_uv(0, 1)     # Sparco/Peugeot Sport charcoal seat bolster
UV_SEAT_INSERT = tile_uv(1, 1)   # Peugeot Sport blue/grey seat center insert
UV_HARNESS_RED = tile_uv(2, 1)   # Red 6-point racing harness webbing
UV_ALUMINUM = tile_uv(3, 1)      # Drilled aluminum pedals & co-driver footrest

UV_EXTINGUISHER = tile_uv(0, 0)  # Red fire extinguisher bottle + gauge
UV_TIRE_BLACK = tile_uv(1, 0)    # Spare wheel rubber tire
UV_RIM_WHITE = tile_uv(2, 0)     # White multi-spoke WRC spare rim
UV_WHEEL_SUEDE = tile_uv(3, 0)   # Suede steering wheel rim + 12-o'clock yellow stripe


def generate_cockpit_atlas(filepath: Path):
    """Generate a crisp 512x512 2000-era CMR2-style cockpit texture PNG."""
    atlas = AtlasBuffer(ATLAS_SIZE, TILE)
    set_px = atlas.set_px
    fill_tile = atlas.fill_tile

    # (0, 3) Factory Matter white/silver-grey welded shell
    fill_tile(0, 3, lambda x, y: (
        208 + _noise(x, y) * 10 - (10 if (x % 32 == 0 or y % 32 == 0) else 0),
        212 + _noise(x, y) * 10 - (10 if (x % 32 == 0 or y % 32 == 0) else 0),
        218 + _noise(x, y) * 10 - (8 if (x % 32 == 0 or y % 32 == 0) else 0),
    ))

    # (1, 3) Pure Rally White Matter rollcage tubes
    fill_tile(1, 3, lambda x, y: (
        234 + _noise(x, y) * 6,
        236 + _noise(x, y) * 6,
        240 + _noise(x, y) * 6,
    ))

    # (2, 3) Black FIA foam padding (subtle matte rib)
    fill_tile(2, 3, lambda x, y: (
        28 + _noise(x, y) * 8 + (4 if (y // 4) % 2 == 0 else 0),
        29 + _noise(x, y) * 8 + (4 if (y // 4) % 2 == 0 else 0),
        32 + _noise(x, y) * 8 + (4 if (y // 4) % 2 == 0 else 0),
    ))

    # (3, 3) Flocked dark charcoal dashboard alcantara
    fill_tile(3, 3, lambda x, y: (
        34 + _noise(x, y) * 14,
        36 + _noise(x, y) * 14,
        40 + _noise(x, y) * 14,
    ))

    # (0, 2) Woven dark carbon fiber
    def carbon(x, y):
        weave = ((x // 3) + (y // 3)) % 2
        diag = ((x + y) % 6) < 3
        base = 42 if weave else 28
        if diag:
            base += 6
        n = _noise(x, y) * 5
        return (base + n, base + 2 + n, base + 5 + n)
    fill_tile(0, 2, carbon)

    # (1, 2) Magneti Marelli digital dash + shift LED bar
    def marelli(x, y):
        # Outer bezel
        if x < 10 or x >= 118 or y < 12 or y >= 116:
            return (24, 26, 30)
        # Shift light LED bar across top
        if 18 <= y <= 28 and 18 <= x <= 110:
            slot = (x - 18) // 10
            if (x - 18) % 10 < 7:
                if slot < 4:
                    return (40, 225, 85)     # Green shift LEDs
                elif slot < 7:
                    return (245, 195, 35)    # Amber shift LEDs
                else:
                    return (240, 45, 45)     # Red shift LEDs
            return (18, 22, 24)
        # Dark green-tinted LCD screen area
        if 34 <= y <= 106 and 16 <= x <= 112:
            # Subtle RPM arc / bar
            if 40 <= y <= 50 and 22 <= x <= 90:
                return (140, 220, 155)
            # Big gear digit box (right side)
            if 56 <= y <= 98 and 76 <= x <= 104:
                if (60 <= y <= 65 or 74 <= y <= 79 or 90 <= y <= 95) and 82 <= x <= 98:
                    return (170, 240, 175)
                if 60 <= y <= 95 and 94 <= x <= 99:
                    return (170, 240, 175)
                return (22, 42, 32)
            # Telemetry readouts (left side)
            if (62 <= y <= 68 or 76 <= y <= 82 or 90 <= y <= 96) and 24 <= x <= 64:
                return (125, 200, 140)
            return (26, 48, 38)
        return (32, 35, 40)
    fill_tile(1, 2, marelli)

    # (2, 2) Center switch console (toggle switches + red master/extinguisher)
    def switches(x, y):
        r, g, b = carbon(x, y)
        # 2 rows of silver toggle switches
        for row_y in (28, 62):
            for col_x in (24, 52, 80, 104):
                if abs(x - col_x) <= 6 and abs(y - row_y) <= 8:
                    if abs(x - col_x) <= 2 and abs(y - row_y) <= 5:
                        return (215, 220, 225)
                    return (60, 65, 72)
                # Indicator LED above switch
                if abs(x - col_x) <= 3 and abs(y - (row_y - 13)) <= 3:
                    return (235, 65, 45) if col_x == 24 else (65, 205, 95)
        # Red master cut-off / fire button at bottom
        if 86 <= y <= 112 and 24 <= x <= 56:
            return (215, 35, 35)
        if 86 <= y <= 112 and 72 <= x <= 106:
            return (235, 190, 35)
        return (r, g, b)
    fill_tile(2, 2, switches)

    # (3, 2) Co-driver Terratrip / Coralba rally computer
    def tripmaster(x, y):
        if x < 8 or x >= 120 or y < 8 or y >= 120:
            return (28, 30, 34)
        # Red LED 7-segment display bands
        if 20 <= y <= 44 and 18 <= x <= 110:
            if 26 <= y <= 38 and ((x - 22) % 14) < 9:
                return (245, 55, 45)
            return (38, 12, 12)
        if 54 <= y <= 76 and 18 <= x <= 110:
            if 60 <= y <= 70 and ((x - 22) % 14) < 9:
                return (245, 165, 40)
            return (38, 22, 10)
        # Keypad buttons
        if 86 <= y <= 112 and 18 <= x <= 110:
            if ((x - 18) % 22) < 16 and ((y - 86) % 14) < 10:
                return (70, 76, 84)
        return (36, 38, 44)
    fill_tile(3, 2, tripmaster)

    # (0, 1) Sparco / Peugeot Sport charcoal bucket seat bolster
    fill_tile(0, 1, lambda x, y: (
        30 + _noise(x, y) * 12,
        32 + _noise(x, y) * 12,
        38 + _noise(x, y) * 12,
    ))

    # (1, 1) Peugeot Sport blue/grey seat center insert
    fill_tile(1, 1, lambda x, y: (
        34 + _noise(x, y) * 10 + (6 if (y % 8) < 2 else 0),
        58 + _noise(x, y) * 10 + (6 if (y % 8) < 2 else 0),
        118 + _noise(x, y) * 12 + (8 if (y % 8) < 2 else 0),
    ))

    # (2, 1) Red 6-point racing harness webbing
    fill_tile(2, 1, lambda x, y: (
        196 + (14 if (x % 6) < 2 else 0) + _noise(x, y) * 8,
        28 + _noise(x, y) * 6,
        32 + _noise(x, y) * 6,
    ))

    # (3, 1) Drilled aluminum pedals & co-driver footrest
    def aluminum(x, y):
        cx, cy = (x % 24) - 12, (y % 24) - 12
        if cx * cx + cy * cy <= 22:
            return (38, 42, 48)  # Drilled grip hole
        n = _noise(x, y) * 8
        return (182 + n, 188 + n, 196 + n)
    fill_tile(3, 1, aluminum)

    # (0, 0) Red fire extinguisher bottle
    fill_tile(0, 0, lambda x, y: (
        210 + _noise(x, y) * 8 if y < 102 else 225,
        26 + _noise(x, y) * 6 if y < 102 else 225,
        26 + _noise(x, y) * 6 if y < 102 else 230,
    ))

    # (1, 0) Spare wheel rubber tire
    fill_tile(1, 0, lambda x, y: (
        26 + _noise(x, y) * 10 + (6 if ((x + y) % 12) < 3 else 0),
        27 + _noise(x, y) * 10 + (6 if ((x + y) % 12) < 3 else 0),
        30 + _noise(x, y) * 10 + (6 if ((x + y) % 12) < 3 else 0),
    ))

    # (2, 0) White multi-spoke WRC spare rim
    def rim(x, y):
        dx, dy = x - 64, y - 64
        r = math.hypot(dx, dy)
        if r < 10:
            return (55, 60, 68)
        if r < 54:
            ang = math.atan2(dy, dx)
            spoke = math.cos(ang * 10.0)
            if spoke > 0.15 or r < 18 or r > 46:
                return (232, 234, 238)
            return (48, 52, 58)
        return (32, 34, 38)
    fill_tile(2, 0, rim)

    # (3, 0) Suede steering wheel rim + 12-o'clock yellow stripe (wraps around V)
    def wheel_suede(x, y):
        if 44 <= y <= 84:
            return (238, 200, 32)  # Yellow 12-o'clock centering stripe
        n = _noise(x, y) * 12
        return (32 + n, 34 + n, 38 + n)
    fill_tile(3, 0, wheel_suede)

    atlas.write_png(filepath)


def make_cockpit_material(image_path: Path):
    return make_packed_atlas_material("ap2cockpit", "ap2cockpit.png", image_path, roughness=0.78)


def _set_face_uv(face, uv_layer, uv_box):
    u0, v0, u1, v1 = uv_box
    loops = list(face.loops)
    coords = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    for i, loop in enumerate(loops):
        loop[uv_layer].uv = coords[i % 4]


def add_box(bm, uv_layer, center, size, uv_box, rot_euler=(0.0, 0.0, 0.0)):
    sx, sy, sz = size
    mat = Matrix.Translation(Vector(center)) @ Matrix.Rotation(rot_euler[2], 4, "Z") @ Matrix.Rotation(rot_euler[1], 4, "Y") @ Matrix.Rotation(rot_euler[0], 4, "X") @ Matrix.Diagonal((sx, sy, sz, 1.0))
    res = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    verts = set(res["verts"])
    for f in bm.faces:
        if all(v in verts for v in f.verts):
            _set_face_uv(f, uv_layer, uv_box)


def add_quad_panel(bm, uv_layer, pts, uv_box, thickness=0.0):
    """Add a 4-point quad (or thin extruded panel if thickness > 0)."""
    vs = [bm.verts.new(Vector(p)) for p in pts]
    f = bm.faces.new(vs)
    _set_face_uv(f, uv_layer, uv_box)
    if thickness > 0.0:
        f.normal_update()
        res = bmesh.ops.extrude_face_region(bm, geom=[f])
        new_verts = [e for e in res["geom"] if isinstance(e, bmesh.types.BMVert)]
        bmesh.ops.translate(bm, verts=new_verts, vec=f.normal * thickness)
        for nf in bm.faces:
            if any(v in new_verts for v in nf.verts):
                _set_face_uv(nf, uv_layer, uv_box)


def add_tube(bm, uv_layer, p0, p1, radius, segments, uv_box, cap=False):
    a = Vector(p0)
    b = Vector(p1)
    axis = b - a
    length = axis.length
    if length < 1e-5:
        return
    z_dir = axis / length
    ref = Vector((0, 0, 1)) if abs(z_dir.z) < 0.9 else Vector((1, 0, 0))
    x_dir = ref.cross(z_dir).normalized()
    y_dir = z_dir.cross(x_dir).normalized()

    ring0 = []
    ring1 = []
    for i in range(segments):
        ang = 2.0 * math.pi * i / segments
        off = (x_dir * math.cos(ang) + y_dir * math.sin(ang)) * radius
        ring0.append(bm.verts.new(a + off))
        ring1.append(bm.verts.new(b + off))

    u0, v0, u1, v1 = uv_box
    for i in range(segments):
        j = (i + 1) % segments
        f = bm.faces.new((ring0[i], ring0[j], ring1[j], ring1[i]))
        f.loops[0][uv_layer].uv = (u0, v0)
        f.loops[1][uv_layer].uv = (u1, v0)
        f.loops[2][uv_layer].uv = (u1, v1)
        f.loops[3][uv_layer].uv = (u0, v1)
    if cap:
        u_mid = 0.5 * (u0 + u1)
        v_mid = 0.5 * (v0 + v1)
        u_rad = 0.48 * (u1 - u0)
        v_rad = 0.48 * (v1 - v0)
        for cap_face in (bm.faces.new(list(reversed(ring0))), bm.faces.new(ring1)):
            loops = list(cap_face.loops)
            n = len(loops)
            for idx, loop in enumerate(loops):
                ang = 2.0 * math.pi * idx / n
                loop[uv_layer].uv = (u_mid + u_rad * math.cos(ang), v_mid + v_rad * math.sin(ang))


def build_rollcage(mat):
    """Build the 2000 Peugeot 206 WRC Matter multipoint weld-in rollcage hugging
    the real 206 unibody contour (~2.5-3.5 cm clearance to roof, A/B-pillars & sills)."""
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")
    r = 0.020
    rf = 0.027  # FIA foam padding radius
    seg = 6

    for side in (-1.0, 1.0):
        # Welded steel mounting plinth boxes anchored to real low floorpan + inner rocker sill
        add_box(bm, uv, (side * 0.675, -0.54, -0.515), (0.08, 0.09, 0.05), UV_WHITE_SHELL)
        add_box(bm, uv, (side * 0.665, 0.62, -0.515), (0.08, 0.09, 0.05), UV_WHITE_SHELL)

        # Main B-pillar hoop leg (floor plinth -> beltline -> curved roof cantrail)
        add_tube(bm, uv, (side * 0.675, -0.54, -0.52), (side * 0.675, -0.54, 0.10), r, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.675, -0.54, 0.10), (side * 0.468, -0.54, 0.542), r, seg, UV_CAGE_WHITE)

        # Front A-pillar leg hugging inside the windshield A-pillar
        add_tube(bm, uv, (side * 0.665, 0.62, -0.52), (side * 0.650, 0.62, 0.09), r, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.650, 0.62, 0.09), (side * 0.478, 0.06, 0.500), r, seg, UV_CAGE_WHITE)
        # FIA black foam padding on upper A-pillar bar
        add_tube(bm, uv, (side * 0.585, 0.39, 0.26), (side * 0.505, 0.15, 0.44), rf, seg, UV_CAGE_FOAM, cap=True)

        # Curved upper roof cantrail bar (A-pillar top -> roof crown -> B-pillar top) + FIA foam
        add_tube(bm, uv, (side * 0.478, 0.06, 0.500), (side * 0.472, -0.26, 0.542), r, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.472, -0.26, 0.542), (side * 0.468, -0.54, 0.542), r, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.474, -0.05, 0.524), (side * 0.470, -0.44, 0.542), rf, seg, UV_CAGE_FOAM, cap=True)

        # Longitudinal inner-sill reinforcement bar + side door anti-intrusion X-bars
        add_tube(bm, uv, (side * 0.670, 0.62, -0.45), (side * 0.675, -0.54, -0.45), r * 0.9, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.665, 0.61, -0.43), (side * 0.670, -0.53, 0.05), r * 0.9, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.665, 0.61, 0.05), (side * 0.670, -0.53, -0.43), r * 0.9, seg, UV_CAGE_WHITE)

        # Rear C-pillar stays sloping down to rear shock towers + lower rear diagonal stays
        add_tube(bm, uv, (side * 0.468, -0.54, 0.542), (side * 0.485, -1.24, -0.04), r, seg, UV_CAGE_WHITE)
        add_tube(bm, uv, (side * 0.675, -0.54, -0.48), (side * 0.485, -1.24, -0.38), r * 0.85, seg, UV_CAGE_WHITE)

    # Curved main hoop top cross bar (hugging roof crown z=0.60)
    add_tube(bm, uv, (-0.468, -0.54, 0.542), (0.0, -0.54, 0.560), r, seg, UV_CAGE_WHITE)
    add_tube(bm, uv, (0.0, -0.54, 0.560), (0.468, -0.54, 0.542), r, seg, UV_CAGE_WHITE)
    # Curved windshield header cross bar
    add_tube(bm, uv, (-0.478, 0.06, 0.500), (0.0, 0.10, 0.522), r, seg, UV_CAGE_WHITE)
    add_tube(bm, uv, (0.0, 0.10, 0.522), (0.478, 0.06, 0.500), r, seg, UV_CAGE_WHITE)
    # Roof diagonal bar
    add_tube(bm, uv, (-0.478, 0.06, 0.500), (0.468, -0.54, 0.542), r * 0.85, seg, UV_CAGE_WHITE)
    # Dashboard cross bar
    add_tube(bm, uv, (-0.650, 0.62, 0.04), (0.650, 0.62, 0.04), r * 0.9, seg, UV_CAGE_WHITE)
    # Harness cross bar behind seats
    add_tube(bm, uv, (-0.675, -0.54, 0.02), (0.675, -0.54, 0.02), r * 0.95, seg, UV_CAGE_WHITE)
    # Main hoop rear diagonal X-brace
    add_tube(bm, uv, (-0.468, -0.54, 0.532), (0.665, -0.54, -0.46), r * 0.9, seg, UV_CAGE_WHITE)
    add_tube(bm, uv, (0.468, -0.54, 0.532), (-0.665, -0.54, -0.46), r * 0.9, seg, UV_CAGE_WHITE)
    # Rear shock-tower cross bar
    add_tube(bm, uv, (-0.485, -1.24, -0.04), (0.485, -1.24, -0.04), r * 0.9, seg, UV_CAGE_WHITE)

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new("arceau_cage")
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new("arceau_cage", mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def build_bucket_seat(bm, uv, cx):
    """Add a sculpted low-poly Sparco/Peugeot Sport bucket seat centered at X=cx."""
    # Seat base cushion
    add_box(bm, uv, (cx, -0.10, -0.34), (0.35, 0.42, 0.07), UV_SEAT_INSERT, (0.08, 0.0, 0.0))
    # Side thigh bolsters
    for s in (-1.0, 1.0):
        add_box(bm, uv, (cx + s * 0.185, -0.10, -0.28), (0.055, 0.42, 0.14), UV_SEAT_DARK, (0.08, 0.0, 0.0))
    # Seat backrest (reclined ~16 deg)
    add_box(bm, uv, (cx, -0.34, -0.01), (0.34, 0.07, 0.62), UV_SEAT_INSERT, (-0.26, 0.0, 0.0))
    # Back shell (dark composite)
    add_box(bm, uv, (cx, -0.38, -0.02), (0.38, 0.03, 0.66), UV_SEAT_DARK, (-0.26, 0.0, 0.0))
    # Side torso & shoulder bolsters
    for s in (-1.0, 1.0):
        add_box(bm, uv, (cx + s * 0.185, -0.31, -0.03), (0.055, 0.15, 0.48), UV_SEAT_DARK, (-0.26, 0.0, 0.0))
        # Headrest side ears
        add_box(bm, uv, (cx + s * 0.16, -0.37, 0.26), (0.045, 0.13, 0.17), UV_SEAT_DARK, (-0.24, 0.0, 0.0))
    # 6-point red racing harness straps (over shoulders -> harness bar)
    for s in (-1.0, 1.0):
        add_box(bm, uv, (cx + s * 0.085, -0.29, 0.04), (0.045, 0.015, 0.36), UV_HARNESS_RED, (-0.26, 0.0, 0.0))
        add_tube(bm, uv, (cx + s * 0.085, -0.36, 0.18), (cx + s * 0.095, -0.46, 0.02), 0.014, 4, UV_HARNESS_RED)


def build_interior(mat):
    """Build the 2000 Peugeot 206 WRC stripped tub, cockpit, seats & rear spare wheel."""
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")

    # 1. Real continuous Rally-White welded unibody floorpan sitting 2.5 cm directly ABOVE
    #    the authentic exterior flat floor (carrosserie_08 ap2glodf at Z=-0.585..-0.566)
    #    and joining seamlessly into the boxed inner rocker sills!
    add_box(bm, uv, (0.0, 0.05, -0.545), (1.46, 1.38, 0.020), UV_WHITE_SHELL)
    # Central transmission / exhaust tunnel resting on the real Z=-0.545 floorpan
    add_box(bm, uv, (0.0, 0.05, -0.455), (0.20, 1.36, 0.16), UV_WHITE_SHELL)
    # Welded transverse Matter seat-rail crossmembers anchoring both bucket seats to floorpan
    for sy in (-0.28, 0.06):
        add_box(bm, uv, (-0.31, sy, -0.455), (0.44, 0.035, 0.16), UV_WHITE_SHELL)
        add_box(bm, uv, (0.31, sy, -0.455), (0.44, 0.035, 0.16), UV_WHITE_SHELL)
    # Front firewall bulkhead (full width in footwells, narrowing between front wheel arches)
    add_box(bm, uv, (0.0, 0.72, -0.22), (1.44, 0.035, 0.64), UV_WHITE_SHELL)
    # Rear seat-pan riser stepping up from cabin floorpan (Z=-0.545) to rear boot floor (Z=-0.395)
    add_box(bm, uv, (0.0, -0.78, -0.470), (1.38, 0.32, 0.025), UV_WHITE_SHELL, (0.48, 0.0, 0.0))
    # Rear trunk floorpan (3-4 cm directly above exterior rear flat floor Z=-0.44)
    add_box(bm, uv, (0.0, -1.36, -0.395), (1.02, 0.96, 0.025), UV_WHITE_SHELL)
    add_box(bm, uv, (0.0, -1.73, -0.395), (1.36, 0.22, 0.025), UV_WHITE_SHELL)
    # Rear boot sill weatherstrip lip (recessed cleanly inside rear valance/tailgate)
    add_box(bm, uv, (0.0, -1.83, -0.30), (1.16, 0.04, 0.18), UV_SEAT_DARK)
    for side in (-1.0, 1.0):
        # Boxed inner rocker sill beam (strictly |x| <= 0.742 -> >= 2.5 cm inside outer sill!)
        add_box(bm, uv, (side * 0.692, 0.05, -0.512), (0.100, 1.38, 0.075), UV_WHITE_SHELL)
        # Rear inner quarter panels ahead of rear wheel wells
        add_box(bm, uv, (side * 0.70, -0.78, -0.22), (0.025, 0.36, 0.60), UV_WHITE_SHELL)
        # Rear wheel-arch inner tub walls & strut towers (matching carrosserie_06 |x|=0.523)
        add_box(bm, uv, (side * 0.505, -1.28, -0.20), (0.035, 0.68, 0.38), UV_WHITE_SHELL)
        add_box(bm, uv, (side * 0.485, -1.24, -0.20), (0.10, 0.26, 0.34), UV_WHITE_SHELL)

    # 2. 206 WRC Flocked Dark Charcoal Dashboard (high detail for cockpit camera)
    # Main upper dash deck sloping cleanly under windshield
    add_box(bm, uv, (0.0, 0.56, 0.10), (1.10, 0.40, 0.075), UV_ALCANTARA, (-0.12, 0.0, 0.0))
    # Lower dash body
    add_box(bm, uv, (0.0, 0.52, -0.02), (1.08, 0.32, 0.17), UV_ALCANTARA)
    # Driver instrument binnacle hood (left side, X = -0.32)
    add_box(bm, uv, (-0.32, 0.48, 0.17), (0.34, 0.24, 0.12), UV_ALCANTARA, (-0.10, 0.0, 0.0))
    # Magneti Marelli digital display screen (proud of binnacle, angled toward driver)
    add_quad_panel(
        bm, uv,
        [
            (-0.44, 0.352, 0.11),
            (-0.20, 0.352, 0.11),
            (-0.20, 0.382, 0.215),
            (-0.44, 0.382, 0.215),
        ],
        UV_MARELLI,
        thickness=0.008,
    )
    # Angled carbon center switch console (switches, breakers, extinguisher pull)
    add_box(bm, uv, (0.0, 0.43, -0.06), (0.24, 0.12, 0.30), UV_CARBON, (-0.38, 0.0, 0.0))
    add_quad_panel(
        bm, uv,
        [
            (-0.10, 0.340, -0.16),
            (0.10, 0.340, -0.16),
            (0.10, 0.415, 0.05),
            (-0.10, 0.415, 0.05),
        ],
        UV_SWITCHES,
        thickness=0.008,
    )
    # Co-driver Terratrip / Coralba rally computer (right side, X = +0.32)
    add_quad_panel(
        bm, uv,
        [
            (0.18, 0.358, 0.04),
            (0.44, 0.358, 0.04),
            (0.44, 0.392, 0.16),
            (0.18, 0.392, 0.16),
        ],
        UV_TRIPMASTER,
        thickness=0.012,
    )
    # Interior rearview mirror hanging from windshield header bar
    add_tube(bm, uv, (0.0, 0.12, 0.46), (0.0, 0.16, 0.39), 0.008, 4, UV_CAGE_FOAM)
    add_box(bm, uv, (0.0, 0.16, 0.37), (0.18, 0.025, 0.055), UV_ALCANTARA)

    # Static steering column shaft (wheel rotates separately in volant_cockpit)
    add_tube(bm, uv, (-0.32, 0.24, 0.08), (-0.32, 0.52, 0.01), 0.024, 6, UV_CARBON)
    # Shifter base box (lever & handbrake are separate animated meshes)
    add_box(bm, uv, (-0.08, 0.22, -0.34), (0.08, 0.10, 0.08), UV_CARBON)
    # Angled aluminum co-driver footrest (right footwell, anchored on Z=-0.545 floorpan)
    add_box(bm, uv, (0.33, 0.58, -0.42), (0.32, 0.02, 0.28), UV_ALUMINUM, (-0.65, 0.0, 0.0))
    # Red fire extinguisher bottle mounted on real co-driver floorpan
    add_tube(bm, uv, (0.18, 0.36, -0.48), (0.46, 0.36, -0.48), 0.050, 8, UV_EXTINGUISHER, cap=True)

    # 4. Two Sparco / Peugeot Sport bucket seats + 6-point harnesses
    build_bucket_seat(bm, uv, -0.31)  # Driver (LHD)
    build_bucket_seat(bm, uv, 0.31)   # Co-driver

    # 5. Rear bay: full-size strapped WRC spare wheel (visible through rear hatch)
    sp_center = Vector((0.0, -1.16, -0.30))
    # Outer rubber tire cylinder (12-sided, low poly)
    add_tube(bm, uv, sp_center + Vector((0, 0, -0.095)), sp_center + Vector((0, 0, 0.095)), 0.295, 12, UV_TIRE_BLACK, cap=True)
    # White multi-spoke WRC rim face slightly proud on top
    add_tube(bm, uv, sp_center + Vector((0, 0, 0.090)), sp_center + Vector((0, 0, 0.105)), 0.205, 12, UV_RIM_WHITE, cap=True)
    # Cross hold-down straps
    add_box(bm, uv, (0.0, -1.16, -0.19), (0.62, 0.045, 0.012), UV_HARNESS_RED)
    add_box(bm, uv, (0.0, -1.16, -0.19), (0.045, 0.62, 0.012), UV_HARNESS_RED)

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new("cockpit_interieur")
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new("cockpit_interieur", mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def _finish_mesh(name, bm, mat, location=None, rotation_euler=None):
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    obj = bpy.data.objects.new(name, mesh)
    if location is not None:
        obj.location = Vector(location)
    if rotation_euler is not None:
        obj.rotation_euler = rotation_euler
    bpy.context.scene.collection.objects.link(obj)
    return obj


def build_steering_wheel(mat):
    """Build a separate 3-spoke deep-dish rally steering wheel (rotates on column)."""
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")

    hub_r = 0.042
    rim_r = 0.165
    tube_r = 0.017
    ring_segs = 14
    tube_segs = 6

    # Center boss / horn pad (static column shaft lives in cockpit_interieur)
    add_tube(bm, uv, (0.0, -0.02, 0.0), (0.0, 0.05, 0.0), hub_r, 8, UV_CARBON, cap=True)

    # 3 deep-dish spokes (left, right, bottom)
    for deg in (170.0, 10.0, -90.0):
        rad = math.radians(deg)
        p_out = (math.cos(rad) * (rim_r - 0.01), -0.055, math.sin(rad) * (rim_r - 0.01))
        add_tube(bm, uv, (0.0, 0.0, 0.0), p_out, 0.013, 4, UV_CAGE_FOAM)

    # Suede steering wheel rim (torus-like segmented ring)
    for i in range(ring_segs):
        a0 = 2.0 * math.pi * i / ring_segs
        a1 = 2.0 * math.pi * (i + 1) / ring_segs
        p0 = (math.cos(a0) * rim_r, -0.06, math.sin(a0) * rim_r)
        p1 = (math.cos(a1) * rim_r, -0.06, math.sin(a1) * rim_r)
        mid_deg = math.degrees((a0 + a1) * 0.5) % 360.0
        uv_box = UV_WHEEL_SUEDE if 75.0 <= mid_deg <= 105.0 else UV_CAGE_FOAM
        add_tube(bm, uv, p0, p1, tube_r, tube_segs, uv_box)

    return _finish_mesh("volant_cockpit", bm, mat, location=(-0.32, 0.20, 0.09), rotation_euler=(-0.25, 0.0, 0.0))


def build_animated_controls(mat):
    """Build separate animated cockpit controls: shifter, handbrake, and 3 hanging pedals."""
    created = []

    # Sequential gear lever
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")
    add_tube(bm, uv, (-0.08, 0.22, -0.24), (-0.09, 0.20, 0.08), 0.009, 6, UV_ALUMINUM)
    add_tube(bm, uv, (-0.09, 0.20, 0.07), (-0.092, 0.195, 0.15), 0.017, 6, UV_CAGE_FOAM, cap=True)
    created.append(_finish_mesh("levier_vitesse", bm, mat))

    # Vertical hydraulic handbrake lever
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")
    add_tube(bm, uv, (0.01, 0.14, -0.24), (0.01, 0.10, 0.06), 0.009, 6, UV_ALUMINUM)
    add_tube(bm, uv, (0.01, 0.10, 0.05), (0.01, 0.08, 0.13), 0.016, 6, UV_CAGE_FOAM, cap=True)
    created.append(_finish_mesh("frein_a_main", bm, mat))

    # 3 hanging drilled aluminum pedals (clutch, brake, throttle)
    for name, px in (("pedale_embrayage", -0.41), ("pedale_frein", -0.32), ("pedale_accel", -0.23)):
        bm = bmesh.new()
        uv = bm.loops.layers.uv.new("UVMap")
        add_tube(bm, uv, (px, 0.62, -0.10), (px, 0.64, -0.26), 0.007, 4, UV_ALUMINUM)
        add_box(bm, uv, (px, 0.64, -0.27), (0.055, 0.015, 0.105), UV_ALUMINUM, (-0.28, 0.0, 0.0))
        created.append(_finish_mesh(name, bm, mat))

    return created


def remove_old_interior():
    # Remove any previous generated objects on re-run
    for name in (
        "arceau_cage",
        "cockpit_interieur",
        "volant_cockpit",
        "levier_vitesse",
        "frein_a_main",
        "pedale_embrayage",
        "pedale_frein",
        "pedale_accel",
    ):
        old = bpy.data.objects.get(name)
        if old is not None:
            bpy.data.objects.remove(old, do_unlink=True)

    # Remove old ap2intdf AND ap2glidf 2D interior/driver faces from carrosserie_06
    # (real inner/outer glass panes live in carrosserie_07 and remain untouched).
    body06 = bpy.data.objects.get("carrosserie_06")
    if body06 is not None and body06.type == "MESH":
        old_slots = [i for i, m in enumerate(body06.data.materials) if m and m.name in ("ap2intdf", "ap2glidf")]
        if old_slots:
            bm = bmesh.new()
            bm.from_mesh(body06.data)
            to_del = [f for f in bm.faces if f.material_index in old_slots]
            if to_del:
                bmesh.ops.delete(bm, geom=to_del, context="FACES")
                orphan = [v for v in bm.verts if not v.link_faces]
                if orphan:
                    bmesh.ops.delete(bm, geom=orphan, context="VERTS")
            bm.to_mesh(body06.data)
            bm.free()
            body06.data.update()
            for idx in reversed(old_slots):
                body06.data.materials.pop(index=idx)


def render_previews(render_dir: Path):
    render_dir.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "BLENDER_WORKBENCH"
    scene.display.shading.light = "STUDIO"
    scene.display.shading.color_type = "TEXTURE"
    scene.render.resolution_x = 960
    scene.render.resolution_y = 600
    scene.render.image_settings.file_format = "PNG"

    cam_data = bpy.data.cameras.new("PreviewCam")
    cam_obj = bpy.data.objects.new("PreviewCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    def shoot(filename, pos, target, lens=28.0, hide_exterior=False):
        hidden = []
        if hide_exterior:
            for obj in bpy.data.objects:
                if obj.type == "MESH" and obj.name.startswith("carrosserie_"):
                    obj.hide_render = True
                    hidden.append(obj)
        cam_data.lens = lens
        cam_obj.location = Vector(pos)
        direction = Vector(target) - cam_obj.location
        cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = str(render_dir / filename)
        bpy.ops.render.render(write_still=True)
        for obj in hidden:
            obj.hide_render = False

    # 1. Driver cockpit POV (eyes in driver seat looking at wheel, dash & road)
    shoot("206_cockpit_pov.png", (-0.33, -0.18, 0.33), (-0.30, 0.65, 0.10), lens=22.0)
    # 2. 3/4 front interior (exterior hidden to inspect dashboard, cage, seats)
    shoot("206_front_interior.png", (-1.15, 1.05, 0.55), (0.0, -0.10, -0.05), lens=32.0, hide_exterior=True)
    # 3. 3/4 rear interior (exterior hidden to inspect X-brace, harnesses, spare wheel)
    shoot("206_rear_interior.png", (1.25, -1.75, 0.55), (0.0, -0.35, -0.05), lens=32.0, hide_exterior=True)
    # 4. Full car 3/4 front (verify zero poke-through!)
    shoot("206_full_exterior.png", (-2.4, 2.7, 0.95), (0.0, 0.0, 0.0), lens=42.0, hide_exterior=False)

    bpy.data.objects.remove(cam_obj, do_unlink=True)
    bpy.data.cameras.remove(cam_data, do_unlink=True)


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--renders", type=Path, default=None)
    parser.add_argument("--save-as", type=Path, default=None)
    args = parser.parse_args(argv)

    with tempfile.TemporaryDirectory(prefix="206-cockpit-") as tmp:
        atlas_path = Path(tmp) / "ap2cockpit.png"
        generate_cockpit_atlas(atlas_path)
        mat = make_cockpit_material(atlas_path)
        remove_old_interior()
        cage = build_rollcage(mat)
        interior = build_interior(mat)
        wheel = build_steering_wheel(mat)
        controls = build_animated_controls(mat)

        # Report triangle counts
        def tri_count(obj):
            return sum(len(p.vertices) - 2 for p in obj.data.polygons)

        c_t = tri_count(cage)
        i_t = tri_count(interior)
        w_t = tri_count(wheel)
        ctrl_t = sum(tri_count(o) for o in controls)
        total = sum(tri_count(o) for o in bpy.data.objects if o.type == "MESH")
        print(f"206 WRC interior built: arceau_cage={c_t} tris, cockpit_interieur={i_t} tris, volant_cockpit={w_t} tris, controls={ctrl_t} tris (new={c_t+i_t+w_t+ctrl_t}, total_car={total} tris)")

        if args.save_as is not None:
            bpy.ops.wm.save_as_mainfile(filepath=str(args.save_as.resolve()))
        else:
            bpy.ops.wm.save_mainfile()
        if args.renders is not None:
            render_previews(args.renders)


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
