"""Build an authentic low-poly 2000 Peugeot 206 WRC XU9J4 engine bay,
telescoping hood/tailgate gas struts, and split detachable/articulated panels
(mirrors, doors, front bumper) inside peugeot-206-sdk.blend.

Coordinate convention in peugeot-206-sdk.blend:
  -X = driver left (_g), +X = co-driver right (_d)
  +Y = front (nose),     -Y = rear (tail)
  +Z = up,               -Z = down

Usage:
  blender --factory-startup -b target/exports/car-sdk/peugeot-206-sdk.blend \
    --python-exit-code 1 --python tools/build_206_engine_and_panels.py -- \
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


# 4x4 procedural engine-bay & strut atlas (col, row from bottom):
UV_BAY_WHITE = tile_uv(0, 3)      # Matter welded white engine bay / firewall / rails
UV_ALLOY_CAST = tile_uv(1, 3)     # Cast aluminum XU9J4 block / head / Xtrac gearbox
UV_CARBON_WEAVE = tile_uv(2, 3)   # Carbon-kevlar WRC airbox & cam cover
UV_PEUGEOT_CAM = tile_uv(3, 3)    # Peugeot Sport blue/red cam cover & 16V detail

UV_SAMCO_BLUE = tile_uv(0, 2)     # Samco blue silicone boost hoses + Mikalor clamp
UV_RAD_FINS = tile_uv(1, 2)       # Tilted aluminum intercooler / radiator core fins
UV_HEAT_SHIELD = tile_uv(2, 2)    # Silver/gold turbo heat shield & exhaust wrap
UV_TURBO_IRON = tile_uv(3, 2)     # Garrett TR30R exhaust turbine / dark iron manifold

UV_ANODIZED_BLUE = tile_uv(0, 1)  # Anodized blue MacPherson camber strut tops
UV_ECU_BLACK = tile_uv(1, 1)      # Magneti Marelli black wiring loom / coil packs / plastic
UV_BRAIDED_HOSE = tile_uv(2, 1)   # Steel braided aeroquip lines
UV_RESERVOIR = tile_uv(3, 1)      # Translucent/alloy fluid reservoirs & red isolator

UV_STRUT_BODY = tile_uv(0, 0)     # Matte black gas strut cylinder
UV_STRUT_CHROME = tile_uv(1, 0)   # Polished chrome gas strut piston rod
UV_STRUT_BRACE = tile_uv(2, 0)    # Brushed motorsport alloy strut tower brace
UV_DARK_SHADOW = tile_uv(3, 0)    # Deep engine-bay lower cavity shadow

# 4x4 ap2cockpit.png atlas tiles (col, row from bottom):
CK_WHITE = tile_uv(1, 3)          # Matter welded white painted steel
CK_CARBON = tile_uv(0, 2)         # Dark carbon-kevlar weave (door card)
CK_RUBBER = tile_uv(0, 1)         # Matte charcoal rubber / window frame
CK_RED_STRAP = tile_uv(2, 1)      # Motorsport red fabric pull strap
CK_ALLOY_LATCH = tile_uv(3, 1)    # Drilled aluminum alloy latch plate
CK_RIBBED_TRIM = tile_uv(1, 0)    # Dark diagonal ribbed bolster/trim


def generate_engine_atlas(filepath: Path):
    atlas = AtlasBuffer(ATLAS_SIZE, TILE)
    set_px = atlas.set_px
    fill_tile = atlas.fill_tile

    # (0, 3) Matter welded white engine bay
    fill_tile(0, 3, lambda x, y: (
        204 + _noise(x, y) * 12 - (12 if (x % 32 == 0 or y % 32 == 0) else 0),
        208 + _noise(x, y) * 12 - (12 if (x % 32 == 0 or y % 32 == 0) else 0),
        214 + _noise(x, y) * 12 - (10 if (x % 32 == 0 or y % 32 == 0) else 0),
    ))

    # (1, 3) Cast aluminum block / gearbox / plenum
    fill_tile(1, 3, lambda x, y: (
        162 + _noise(x, y) * 18 + (8 if (y // 6) % 2 == 0 else -6),
        165 + _noise(x, y) * 18 + (8 if (y // 6) % 2 == 0 else -6),
        170 + _noise(x, y) * 18 + (8 if (y // 6) % 2 == 0 else -6),
    ))

    # (2, 3) Carbon-kevlar weave (WRC airbox & cover)
    fill_tile(2, 3, lambda x, y: (
        34 + (14 if ((x // 4) + (y // 4)) % 2 == 0 else 0) + _noise(x, y) * 6,
        36 + (13 if ((x // 4) + (y // 4)) % 2 == 0 else 0) + _noise(x, y) * 6,
        40 + (12 if ((x // 4) + (y // 4)) % 2 == 0 else 0) + _noise(x, y) * 6,
    ))

    # (3, 3) Peugeot Sport cam cover (silver-grey with blue/red rally stripe)
    def cam_px(x, y):
        if 48 <= y <= 62:
            return (26, 62, 168)
        if 64 <= y <= 72:
            return (198, 34, 38)
        rib = 10 if (x % 16 < 3) else 0
        return (176 + rib + _noise(x, y) * 10, 180 + rib + _noise(x, y) * 10, 186 + rib + _noise(x, y) * 10)
    fill_tile(3, 3, cam_px)

    # (0, 2) Samco blue silicone boost hose + silver clamp band
    def samco_px(x, y):
        if 10 <= x <= 20 or 108 <= x <= 118:
            return (200 + _noise(x, y) * 12, 204 + _noise(x, y) * 12, 210 + _noise(x, y) * 12)
        return (24 + _noise(x, y) * 8, 86 + _noise(x, y) * 10, 198 + _noise(x, y) * 10)
    fill_tile(0, 2, samco_px)

    # (1, 2) Radiator / intercooler aluminum fins
    fill_tile(1, 2, lambda x, y: (
        138 + (28 if y % 4 < 2 else -22) + (12 if x % 8 < 2 else 0),
        142 + (28 if y % 4 < 2 else -22) + (12 if x % 8 < 2 else 0),
        148 + (28 if y % 4 < 2 else -22) + (12 if x % 8 < 2 else 0),
    ))

    # (2, 2) Metallic / gold heat shield & turbo wrap
    fill_tile(2, 2, lambda x, y: (
        186 + (14 if ((x + y) // 5) % 2 == 0 else -10) + _noise(x, y) * 14,
        168 + (12 if ((x + y) // 5) % 2 == 0 else -10) + _noise(x, y) * 14,
        124 + (10 if ((x + y) // 5) % 2 == 0 else -8) + _noise(x, y) * 12,
    ))

    # (3, 2) Dark cast iron turbo / manifold
    fill_tile(3, 2, lambda x, y: (
        78 + _noise(x, y) * 16,
        68 + _noise(x, y) * 14,
        62 + _noise(x, y) * 12,
    ))

    # (0, 1) Anodized blue WRC strut top mount
    fill_tile(0, 1, lambda x, y: (
        30 + _noise(x, y) * 10,
        92 + _noise(x, y) * 12,
        184 + _noise(x, y) * 14,
    ))

    # (1, 1) Matte black technical plastic / ECU / coil packs
    fill_tile(1, 1, lambda x, y: (
        28 + _noise(x, y) * 8,
        30 + _noise(x, y) * 8,
        34 + _noise(x, y) * 8,
    ))

    # (2, 1) Steel braided hose
    fill_tile(2, 1, lambda x, y: (
        132 + (22 if ((x + y) // 3) % 2 == 0 else -18),
        135 + (22 if ((x + y) // 3) % 2 == 0 else -18),
        140 + (22 if ((x + y) // 3) % 2 == 0 else -18),
    ))

    # (3, 1) Alloy/coolant reservoir with red cap band
    fill_tile(3, 1, lambda x, y: (
        (192, 38, 36) if y < 22 else (196 + _noise(x, y) * 10, 200 + _noise(x, y) * 10, 204 + _noise(x, y) * 10)
    ))

    # (0, 0) Matte black gas strut cylinder
    fill_tile(0, 0, lambda x, y: (
        22 + _noise(x, y) * 6,
        24 + _noise(x, y) * 6,
        26 + _noise(x, y) * 6,
    ))

    # (1, 0) Polished chrome piston rod
    fill_tile(1, 0, lambda x, y: (
        218 + (16 if abs(x - 64) < 22 else -12) + _noise(x, y) * 6,
        222 + (16 if abs(x - 64) < 22 else -12) + _noise(x, y) * 6,
        228 + (16 if abs(x - 64) < 22 else -12) + _noise(x, y) * 6,
    ))

    # (2, 0) Brushed alloy strut brace
    fill_tile(2, 0, lambda x, y: (
        184 + _noise(x, y) * 10 + (8 if y % 4 == 0 else 0),
        188 + _noise(x, y) * 10 + (8 if y % 4 == 0 else 0),
        194 + _noise(x, y) * 10 + (8 if y % 4 == 0 else 0),
    ))

    # (3, 0) Deep lower engine bay shadow
    fill_tile(3, 0, lambda x, y: (
        18 + _noise(x, y) * 6,
        20 + _noise(x, y) * 6,
        22 + _noise(x, y) * 6,
    ))

    atlas.write_png(filepath)


def make_engine_material(image_path: Path):
    return make_packed_atlas_material("ap2engine", "ap2engine.png", image_path, roughness=0.55)


def _set_face_uv(face, uv_layer, uv_box):
    u0, v0, u1, v1 = uv_box
    loops = list(face.loops)
    coords = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    for i, loop in enumerate(loops):
        loop[uv_layer].uv = coords[i % 4]


def add_box(bm, uv_layer, center, size, uv_box, rot_euler=(0.0, 0.0, 0.0)):
    sx, sy, sz = size
    mat = (
        Matrix.Translation(Vector(center))
        @ Matrix.Rotation(rot_euler[2], 4, "Z")
        @ Matrix.Rotation(rot_euler[1], 4, "Y")
        @ Matrix.Rotation(rot_euler[0], 4, "X")
        @ Matrix.Diagonal((sx, sy, sz, 1.0))
    )
    res = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    verts = set(res["verts"])
    for f in bm.faces:
        if all(v in verts for v in f.verts):
            _set_face_uv(f, uv_layer, uv_box)


def add_tube(bm, uv_layer, p0, p1, radius, segments, uv_box, cap=True):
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
        u_rad = 0.45 * (u1 - u0)
        v_rad = 0.45 * (v1 - v0)
        for cap_face in (bm.faces.new(list(reversed(ring0))), bm.faces.new(ring1)):
            loops = list(cap_face.loops)
            n = len(loops)
            for idx, loop in enumerate(loops):
                ang = 2.0 * math.pi * idx / n
                loop[uv_layer].uv = (u_mid + u_rad * math.cos(ang), v_mid + v_rad * math.sin(ang))


def split_faces_to_new_object(src_name: str, dst_name: str, predicate):
    """Idempotently extract matching faces from src_name into a new object dst_name."""
    if bpy.data.objects.get(dst_name) is not None:
        return
    src = bpy.data.objects.get(src_name)
    if src is None or src.type != "MESH":
        return

    bm_src = bmesh.new()
    bm_src.from_mesh(src.data)
    uv_src = bm_src.loops.layers.uv.active
    matched = [f for f in bm_src.faces if predicate(src, f)]
    if not matched:
        bm_src.free()
        return

    bm_dst = bmesh.new()
    uv_dst = bm_dst.loops.layers.uv.new(uv_src.name if uv_src else "UVMap")
    vert_map = {}
    for f in matched:
        new_verts = []
        for v in f.verts:
            nv = vert_map.get(v.index)
            if nv is None:
                nv = bm_dst.verts.new(v.co)
                vert_map[v.index] = nv
            new_verts.append(nv)
        nf = bm_dst.faces.new(new_verts)
        nf.material_index = f.material_index
        if uv_src is not None:
            for l_src, l_dst in zip(f.loops, nf.loops):
                l_dst[uv_dst].uv = l_src[uv_src].uv.copy()

    bmesh.ops.delete(bm_src, geom=matched, context="FACES")
    orphan = [v for v in bm_src.verts if not v.link_faces]
    if orphan:
        bmesh.ops.delete(bm_src, geom=orphan, context="VERTS")
    bm_src.to_mesh(src.data)
    bm_src.free()
    src.data.update()

    dst_mesh = bpy.data.meshes.new(dst_name)
    bm_dst.to_mesh(dst_mesh)
    bm_dst.free()
    for m in src.data.materials:
        dst_mesh.materials.append(m)
    dst_mesh.update()
    dst_obj = bpy.data.objects.new(dst_name, dst_mesh)
    dst_obj.matrix_world = src.matrix_world.copy()
    bpy.context.scene.collection.objects.link(dst_obj)


def clean_fake_underhood_and_trunk():
    """Remove fake 2D under-hood & trunk-back ap2dbodf faces from carrosserie_14."""
    obj = bpy.data.objects.get("carrosserie_14")
    if obj is None or obj.type != "MESH":
        return
    body_slots = [i for i, m in enumerate(obj.data.materials) if m and m.name == "ap2dbodf"]
    if not body_slots:
        return
    mw = obj.matrix_world
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    to_del = []
    for f in bm.faces:
        if f.material_index in body_slots:
            cy = sum((mw @ v.co).y for v in f.verts) / len(f.verts)
            if cy > 0.5 or cy < -1.5:
                to_del.append(f)
    if to_del:
        bmesh.ops.delete(bm, geom=to_del, context="FACES")
        orphan = [v for v in bm.verts if not v.link_faces]
        if orphan:
            bmesh.ops.delete(bm, geom=orphan, context="VERTS")
        bm.to_mesh(obj.data)
        obj.data.update()
    bm.free()


def split_detachable_panels():
    # 1. Left & right side mirrors from carrosserie_08 (Blender -X = driver left _g, +X = right _d)
    def is_mirror(sgn):
        def pred(obj, f):
            mw = obj.matrix_world
            return all(
                (mw @ v.co).x * sgn > 0.72
                and 0.44 <= (mw @ v.co).y <= 0.62
                and 0.06 <= (mw @ v.co).z <= 0.22
                for v in f.verts
            )
        return pred

    split_faces_to_new_object("carrosserie_08", "retroviseur_g", is_mirror(-1.0))
    split_faces_to_new_object("carrosserie_08", "retroviseur_d", is_mirror(1.0))

    # 2. Left & right lower door skins from carrosserie_08 (ap2dbodf only)
    def is_door(sgn):
        def pred(obj, f):
            mat = obj.data.materials[f.material_index] if f.material_index < len(obj.data.materials) else None
            if mat is None or mat.name != "ap2dbodf":
                return False
            mw = obj.matrix_world
            return all(
                (mw @ v.co).x * sgn > 0.74
                and -0.63 <= (mw @ v.co).y <= 0.75
                and -0.49 <= (mw @ v.co).z <= 0.15
                for v in f.verts
            )
        return pred

    split_faces_to_new_object("carrosserie_08", "porte_g", is_door(-1.0))
    split_faces_to_new_object("carrosserie_08", "porte_d", is_door(1.0))

    # 3. Front bumper from carrosserie_05 (keep front fenders & rear exhaust intact)
    def is_front_bumper(obj, f):
        mw = obj.matrix_world
        pts = [mw @ v.co for v in f.verts]
        ys = [p.y for p in pts]
        zs = [p.z for p in pts]
        xs = [p.x for p in pts]
        cy = sum(ys) / len(ys)
        if cy < 1.38:
            return False
        if max(zs) > -0.02:
            return False
        return min(ys) > 1.38 or (max(abs(x) for x in xs) < 0.36 and cy > 1.40)

    split_faces_to_new_object("carrosserie_05", "pare_chocs_av", is_front_bumper)


def build_engine_bay(mat):
    """Build authentic 2000 Peugeot 206 WRC XU9J4 2.0L Turbo engine bay (~480 tris)."""
    old = bpy.data.objects.get("moteur_baie")
    if old is not None:
        bpy.data.objects.remove(old, do_unlink=True)

    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")

    # 1. Welded Matter white engine-bay tub (firewall, aprons, rails, slam panel)
    # Strictly inside X[-0.55,+0.55], Y[+0.78,+1.70], below hood slope Z_max(y)
    add_box(bm, uv, (0.0, 0.79, -0.14), (1.08, 0.03, 0.50), UV_BAY_WHITE)   # Firewall bulkhead
    add_box(bm, uv, (0.0, 1.24, -0.41), (0.86, 0.88, 0.02), UV_DARK_SHADOW) # Lower bay belly
    for side in (-1.0, 1.0):
        # Inner fender aprons & longitudinal chassis rails (recessed cleanly below sloping hood!)
        add_box(bm, uv, (side * 0.52, 1.15, -0.23), (0.03, 0.70, 0.22), UV_BAY_WHITE)
        add_box(bm, uv, (side * 0.38, 1.24, -0.34), (0.07, 0.88, 0.09), UV_BAY_WHITE)
        # MacPherson strut towers (X = ±0.48, Y = 1.16) + anodized blue camber plates
        add_tube(bm, uv, (side * 0.47, 1.16, -0.34), (side * 0.47, 1.16, -0.02), 0.085, 8, UV_BAY_WHITE)
        add_tube(bm, uv, (side * 0.47, 1.16, -0.02), (side * 0.47, 1.16, 0.005), 0.058, 8, UV_ANODIZED_BLUE)
        add_tube(bm, uv, (side * 0.47, 1.16, 0.005), (side * 0.47, 1.16, 0.022), 0.016, 6, UV_STRUT_CHROME)
        # Matter triangulation tubes from strut tower back to firewall
        add_tube(bm, uv, (side * 0.47, 1.14, -0.02), (side * 0.44, 0.80, 0.03), 0.014, 6, UV_BAY_WHITE)

    # Front radiator core support / slam panel
    add_box(bm, uv, (0.0, 1.69, -0.14), (0.98, 0.04, 0.05), UV_BAY_WHITE)

    # Tubular motorsport strut tower brace across the bay
    add_tube(bm, uv, (-0.47, 1.16, 0.01), (0.47, 1.16, 0.01), 0.017, 6, UV_STRUT_BRACE)

    # 2. Transverse XU9J4 2.0L 16V Turbo engine + Xtrac sequential gearbox
    # Cast aluminum lower block + ribbed sump
    add_box(bm, uv, (0.04, 1.18, -0.27), (0.46, 0.28, 0.22), UV_ALLOY_CAST)
    # Xtrac transverse gearbox on driver-left side (Blender -X)
    add_box(bm, uv, (-0.28, 1.16, -0.25), (0.24, 0.26, 0.20), UV_ALLOY_CAST)
    # 16V aluminum cylinder head
    add_box(bm, uv, (0.05, 1.18, -0.11), (0.44, 0.24, 0.11), UV_ALLOY_CAST)
    # Peugeot Sport cam cover + carbon-kevlar spark plug cover
    add_box(bm, uv, (0.05, 1.18, -0.035), (0.42, 0.21, 0.05), UV_PEUGEOT_CAM)
    add_box(bm, uv, (0.05, 1.18, -0.005), (0.36, 0.08, 0.016), UV_CARBON_WEAVE)
    # Oil filler cap
    add_tube(bm, uv, (0.20, 1.13, -0.01), (0.20, 1.13, 0.012), 0.022, 6, UV_ECU_BLACK)

    # 3. Cast aluminum intake plenum + 4 runners (rear/top of transverse head)
    add_box(bm, uv, (0.04, 0.99, -0.08), (0.40, 0.10, 0.08), UV_ALLOY_CAST)
    for rx in (-0.11, -0.03, 0.05, 0.13):
        add_tube(bm, uv, (rx, 1.03, -0.07), (rx, 1.10, -0.08), 0.022, 6, UV_ALLOY_CAST)

    # 4. Garrett TR30R turbocharger + heat-shielded exhaust manifold (front of head)
    add_box(bm, uv, (0.04, 1.35, -0.14), (0.36, 0.09, 0.09), UV_HEAT_SHIELD)
    # Turbo compressor snail (alloy) + exhaust turbine (dark iron)
    add_tube(bm, uv, (-0.06, 1.38, -0.17), (0.02, 1.38, -0.17), 0.065, 8, UV_ALLOY_CAST)
    add_tube(bm, uv, (0.02, 1.38, -0.17), (0.10, 1.38, -0.17), 0.060, 8, UV_TURBO_IRON)

    # 5. Carbon-fiber WRC sealed airbox + 34mm FIA restrictor (right front, Blender +X)
    add_box(bm, uv, (0.31, 1.44, -0.13), (0.24, 0.28, 0.13), UV_CARBON_WEAVE)
    add_tube(bm, uv, (0.20, 1.40, -0.15), (0.08, 1.39, -0.17), 0.036, 6, UV_SAMCO_BLUE)
    # Front cold-air snorkel into airbox
    add_box(bm, uv, (0.31, 1.61, -0.15), (0.14, 0.10, 0.07), UV_CARBON_WEAVE)

    # 6. Tilted front aluminum radiator & intercooler behind grille
    add_box(bm, uv, (0.0, 1.60, -0.27), (0.68, 0.07, 0.24), UV_RAD_FINS, rot_euler=(0.22, 0.0, 0.0))
    # Samco blue boost pipes: turbo -> intercooler -> intake plenum
    add_tube(bm, uv, (-0.06, 1.38, -0.15), (-0.28, 1.54, -0.22), 0.030, 6, UV_SAMCO_BLUE)
    add_tube(bm, uv, (-0.28, 1.54, -0.20), (-0.20, 1.00, -0.08), 0.030, 6, UV_SAMCO_BLUE)

    # 7. Ancillaries: coolant header tank, dry-sump oil catch tank, brake reservoirs, ECU box
    add_tube(bm, uv, (0.42, 0.93, -0.18), (0.42, 0.93, -0.03), 0.055, 8, UV_RESERVOIR)  # Coolant tank
    add_tube(bm, uv, (-0.42, 1.38, -0.24), (-0.42, 1.38, -0.09), 0.050, 8, UV_ALLOY_CAST) # Dry-sump tank
    add_box(bm, uv, (-0.34, 0.86, -0.07), (0.14, 0.08, 0.09), UV_ECU_BLACK)               # Wiring/fuse box
    add_tube(bm, uv, (-0.20, 0.85, -0.04), (-0.20, 0.85, 0.02), 0.024, 6, UV_RESERVOIR)   # Brake fluid pot
    add_tube(bm, uv, (-0.14, 0.85, -0.04), (-0.14, 0.85, 0.02), 0.024, 6, UV_RESERVOIR)   # Clutch fluid pot
    # Braided oil/fuel lines
    add_tube(bm, uv, (-0.42, 1.34, -0.12), (-0.14, 1.24, -0.12), 0.011, 5, UV_BRAIDED_HOSE)

    mesh = bpy.data.meshes.new("moteur_baie")
    bm.to_mesh(mesh)
    bm.free()
    mesh.materials.append(mat)
    mesh.update()
    obj = bpy.data.objects.new("moteur_baie", mesh)
    bpy.context.scene.collection.objects.link(obj)
    return obj


def _ensure_material_slot(obj, mat):
    """Return index of material `mat` on `obj`, appending it if absent."""
    for i, m in enumerate(obj.data.materials):
        if m == mat or (m and mat and m.name == mat.name):
            return i
    obj.data.materials.append(mat)
    return len(obj.data.materials) - 1


def _append_faces_to_object(src_obj, dst_obj, bm_src, matched_faces, uv_src):
    """Copy `matched_faces` (in src_obj local space) into `dst_obj`, preserving materials & UVs."""
    if not matched_faces:
        return
    mw_src = src_obj.matrix_world
    inv_dst = dst_obj.matrix_world.inverted()
    xform = inv_dst @ mw_src

    bm_dst = bmesh.new()
    bm_dst.from_mesh(dst_obj.data)
    uv_dst = bm_dst.loops.layers.uv.active or bm_dst.loops.layers.uv.new("UVMap")

    # Map src material index -> dst material index
    mat_map = {}
    for f in matched_faces:
        if f.material_index not in mat_map:
            src_mat = (
                src_obj.data.materials[f.material_index]
                if f.material_index < len(src_obj.data.materials)
                else None
            )
            mat_map[f.material_index] = _ensure_material_slot(dst_obj, src_mat) if src_mat else 0

    vert_map = {}
    for f in matched_faces:
        new_verts = []
        for v in f.verts:
            nv = vert_map.get(v.index)
            if nv is None:
                nv = bm_dst.verts.new(xform @ v.co)
                vert_map[v.index] = nv
            new_verts.append(nv)
        try:
            nf = bm_dst.faces.new(new_verts)
        except ValueError:
            continue
        nf.material_index = mat_map[f.material_index]
        if uv_src is not None:
            for l_src, l_dst in zip(f.loops, nf.loops):
                l_dst[uv_dst].uv = l_src[uv_src].uv.copy()

    bm_dst.to_mesh(dst_obj.data)
    bm_dst.free()
    dst_obj.data.update()


def _clean_degenerate_faces(bm, min_area=1e-6):
    bad = [f for f in bm.faces if f.calc_area() < min_area]
    if bad:
        bmesh.ops.delete(bm, geom=bad, context="FACES")
    orphan = [v for v in bm.verts if not v.link_faces]
    if orphan:
        bmesh.ops.delete(bm, geom=orphan, context="VERTS")


def _add_box_mat(bm, uv_layer, mat_idx, center, size, uv_box, rot_euler=(0.0, 0.0, 0.0), inv_mw=None):
    sx, sy, sz = size
    mat = (
        Matrix.Translation(Vector(center))
        @ Matrix.Rotation(rot_euler[2], 4, "Z")
        @ Matrix.Rotation(rot_euler[1], 4, "Y")
        @ Matrix.Rotation(rot_euler[0], 4, "X")
        @ Matrix.Diagonal((sx, sy, sz, 1.0))
    )
    if inv_mw is not None:
        mat = inv_mw @ mat
    res = bmesh.ops.create_cube(bm, size=1.0, matrix=mat)
    verts = set(res["verts"])
    for f in bm.faces:
        if all(v in verts for v in f.verts):
            f.material_index = mat_idx
            _set_face_uv(f, uv_layer, uv_box)


def _add_shell_thickness(bm, uv_layer, source_faces, offset_vec, mat_idx, inner_uv, edge_uv, shrink=0.0, inv_mw=None):
    """Create a solid inner backing + stitched perimeter edge walls for a list of outer faces."""
    if not source_faces:
        return
    if inv_mw is not None:
        offset_vec = inv_mw.to_3x3() @ offset_vec
    src_verts = list({v for f in source_faces for v in f.verts})
    center = sum((v.co for v in src_verts), Vector()) / len(src_verts)
    inner_map = {}
    for v in src_verts:
        p = v.co + offset_vec
        if shrink > 0.0:
            p = p.lerp(center + offset_vec, shrink)
        inner_map[v] = bm.verts.new(p)

    # Inner faces (flipped winding so normals point inward/away from outer skin)
    for f in source_faces:
        ivs = [inner_map[v] for v in reversed(f.verts)]
        try:
            nf = bm.faces.new(ivs)
            nf.material_index = mat_idx
            _set_face_uv(nf, uv_layer, inner_uv)
        except ValueError:
            pass

    # Perimeter boundary edges of source_faces
    face_set = set(source_faces)
    for f in source_faces:
        loops = list(f.loops)
        for loop in loops:
            e = loop.edge
            linked_in = sum(1 for lf in e.link_faces if lf in face_set)
            if linked_in == 1:
                v0 = loop.vert
                v1 = loop.link_loop_next.vert
                try:
                    wf = bm.faces.new((v1, v0, inner_map[v0], inner_map[v1]))
                    wf.material_index = mat_idx
                    _set_face_uv(wf, uv_layer, edge_uv)
                except ValueError:
                    pass


def move_inner_rear_window_to_tailgate():
    """Move ap2glidf rear-window faces (f0..f3) from carrosserie_07 into carrosserie_11
    so there is only ONE rear window and it opens cleanly with the tailgate."""
    src = bpy.data.objects.get("carrosserie_07")
    dst = bpy.data.objects.get("carrosserie_11")
    if src is None or dst is None:
        return
    mw = src.matrix_world
    bm = bmesh.new()
    bm.from_mesh(src.data)
    uv = bm.loops.layers.uv.active
    rear_glass = []
    for f in bm.faces:
        mat = src.data.materials[f.material_index] if f.material_index < len(src.data.materials) else None
        if mat is None or mat.name != "ap2glidf":
            continue
        pts = [mw @ v.co for v in f.verts]
        if max(p.y for p in pts) < -1.20 and max(abs(p.x) for p in pts) < 0.72:
            rear_glass.append(f)
    if rear_glass:
        _append_faces_to_object(src, dst, bm, rear_glass, uv)
        bmesh.ops.delete(bm, geom=rear_glass, context="FACES")
        _clean_degenerate_faces(bm)
        bm.to_mesh(src.data)
        src.data.update()
    bm.free()


def bisect_and_extract_door_windows():
    """Bisect carrosserie_07 side-window faces (ap2glodf + ap2glidf) along the exact painted
    door shut lines of ap2glodf.png and merge them into porte_g and porte_d."""
    src = bpy.data.objects.get("carrosserie_07")
    if src is None:
        return
    mw = src.matrix_world
    inv_mw = mw.inverted()

    # 3 texture-exact shut planes in world (Blender) space:
    # 1. Rear B-pillar shut plane (u_glass ~= 0.425): y = -0.583, normal +Y (door is > 0)
    p_rear = Vector((0.0, -0.583, 0.30))
    n_rear = Vector((0.0, 1.0, 0.0))
    # 2. Roofline cantrail cut plane: (0, +0.06, +0.520) -> (0, -0.583, +0.576)
    #    normal pointing UP/OUT of door (door is < 0)
    p_roof = Vector((0.0, -0.583, 0.576))
    n_roof = Vector((0.0, 0.056, 0.643)).normalized()
    # 3. Front A-pillar cut plane: (0, +0.055, +0.534) -> (0, +0.675, +0.070)
    #    normal pointing FORWARD/UP out of door (door is < 0)
    p_front = Vector((0.0, 0.675, 0.070))
    n_front = Vector((0.0, 0.464, 0.620)).normalized()

    bm = bmesh.new()
    bm.from_mesh(src.data)
    uv = bm.loops.layers.uv.active

    # Select ONLY side-window faces (never touch windshield!)
    def side_geom_for(sgn):
        faces = [
            f for f in bm.faces
            if all((mw @ v.co).x * sgn > 0.45 and (mw @ v.co).y <= 0.85 for v in f.verts)
        ]
        edges = list({e for f in faces for e in f.edges})
        verts = list({v for f in faces for v in f.verts})
        return faces + edges + verts

    for sgn in (-1.0, 1.0):
        for plane_pt, plane_no in ((p_rear, n_rear), (p_roof, n_roof), (p_front, n_front)):
            geom = side_geom_for(sgn)
            if not geom:
                continue
            local_pt = inv_mw @ plane_pt
            local_no = (inv_mw.to_3x3() @ plane_no).normalized()
            bmesh.ops.bisect_plane(
                bm,
                geom=geom,
                plane_co=local_pt,
                plane_no=local_no,
                clear_inner=False,
                clear_outer=False,
            )

    _clean_degenerate_faces(bm, min_area=1e-6)
    bm.faces.ensure_lookup_table()

    for sgn, dst_name in ((-1.0, "porte_g"), (1.0, "porte_d")):
        dst = bpy.data.objects.get(dst_name)
        if dst is None:
            continue
        door_glass_faces = []
        for f in bm.faces:
            pts = [mw @ v.co for v in f.verts]
            if not all(p.x * sgn > 0.45 and p.y <= 0.85 for p in pts):
                continue
            c = sum(pts, Vector()) / len(pts)
            in_rear = (c - p_rear).dot(n_rear) > 0.0
            in_roof = (c - p_roof).dot(n_roof) < 0.0
            in_front = (c - p_front).dot(n_front) < 0.0
            if in_rear and in_roof and in_front:
                door_glass_faces.append(f)
        if door_glass_faces:
            _append_faces_to_object(src, dst, bm, door_glass_faces, uv)
            bmesh.ops.delete(bm, geom=door_glass_faces, context="FACES")

    _clean_degenerate_faces(bm, min_area=1e-6)
    bm.to_mesh(src.data)
    bm.free()
    src.data.update()


def thicken_doors_and_add_cards():
    """Give porte_g and porte_d real 3D thickness (~4.5 cm lower door, ~2.2 cm upper frame)
    and sculpted WRC carbon-fiber door cards using ap2cockpit."""
    ck_mat = bpy.data.materials.get("ap2cockpit")
    if ck_mat is None:
        return

    for sgn, name in ((-1.0, "porte_g"), (1.0, "porte_d")):
        obj = bpy.data.objects.get(name)
        if obj is None:
            continue
        ck_idx = _ensure_material_slot(obj, ck_mat)
        body_slots = {i for i, m in enumerate(obj.data.materials) if m and m.name == "ap2dbodf"}
        glass_out_slots = {i for i, m in enumerate(obj.data.materials) if m and m.name == "ap2glodf"}

        bm = bmesh.new()
        bm.from_mesh(obj.data)
        uv = bm.loops.layers.uv.active or bm.loops.layers.uv.new("UVMap")

        lower_faces = [f for f in bm.faces if f.material_index in body_slots]
        upper_faces = [f for f in bm.faces if f.material_index in glass_out_slots]
        inv_mw = obj.matrix_world.inverted()

        # 1. Lower door 3.8 cm solid thickness + painted Matter white inner shell
        _add_shell_thickness(
            bm, uv, lower_faces,
            offset_vec=Vector((-sgn * 0.038, 0.0, 0.0)),
            mat_idx=ck_idx,
            inner_uv=CK_WHITE,
            edge_uv=CK_WHITE,
            shrink=0.0,
            inv_mw=inv_mw,
        )

        # 2. Upper window frame perimeter thickness (inset 3 mm -> 24 mm inward so zero Z-fighting with ap2glodf!)
        if upper_faces:
            u_set = set(upper_faces)
            in_start = inv_mw.to_3x3() @ Vector((-sgn * 0.003, 0.0, 0.0))
            in_end = inv_mw.to_3x3() @ Vector((-sgn * 0.024, 0.0, 0.0))
            outer_u = {}
            inner_u = {}
            for f in upper_faces:
                for loop in f.loops:
                    e = loop.edge
                    if sum(1 for lf in e.link_faces if lf in u_set) == 1:
                        v0 = loop.vert
                        v1 = loop.link_loop_next.vert
                        if v0 not in outer_u:
                            outer_u[v0] = bm.verts.new(v0.co + in_start)
                            inner_u[v0] = bm.verts.new(v0.co + in_end)
                        if v1 not in outer_u:
                            outer_u[v1] = bm.verts.new(v1.co + in_start)
                            inner_u[v1] = bm.verts.new(v1.co + in_end)
                        try:
                            wf = bm.faces.new((outer_u[v1], outer_u[v0], inner_u[v0], inner_u[v1]))
                            wf.material_index = ck_idx
                            _set_face_uv(wf, uv, CK_RUBBER)
                        except ValueError:
                            pass

        # 3. Sculpted WRC carbon-fiber door card strictly inboard of inner white shell (|x|=0.706)
        cx = sgn * 0.706
        _add_box_mat(bm, uv, ck_idx, (cx, 0.02, -0.18), (0.014, 0.94, 0.40), CK_CARBON, inv_mw=inv_mw)
        # Upper ribbed inner sill / bolster along beltline
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.702, 0.02, 0.045), (0.020, 0.96, 0.042), CK_RIBBED_TRIM, inv_mw=inv_mw)
        # Red WRC fabric door pull strap
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.696, 0.14, -0.10), (0.012, 0.14, 0.030), CK_RED_STRAP, inv_mw=inv_mw)
        # Charcoal interior door release handle
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.697, -0.26, -0.02), (0.014, 0.09, 0.034), CK_RUBBER, inv_mw=inv_mw)
        # Metallic latch mechanism plate on the rear shut face of the door
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.768, -0.602, -0.04), (0.032, 0.012, 0.072), CK_ALLOY_LATCH, inv_mw=inv_mw)

        bm.to_mesh(obj.data)
        bm.free()
        obj.data.update()


def clean_cockpit_door_cards_and_add_jambs():
    """Remove the old static carbon door cards from cockpit_interieur and add finished
    white Matter doorway jambs + rear trunk floor."""
    obj = bpy.data.objects.get("cockpit_interieur")
    if obj is None:
        return
    mw = obj.matrix_world
    inv_mw = mw.inverted()
    ck_idx = 0

    bm = bmesh.new()
    bm.from_mesh(obj.data)
    uv = bm.loops.layers.uv.active or bm.loops.layers.uv.new("UVMap")

    # Delete static door card boxes (|x| in [0.54, 0.59], y in [-0.46, 0.54], z in [-0.40, 0.05])
    to_del = []
    for f in bm.faces:
        pts = [mw @ v.co for v in f.verts]
        if all(
            0.54 <= abs(p.x) <= 0.60
            and -0.46 <= p.y <= 0.54
            and -0.40 <= p.z <= 0.05
            for p in pts
        ):
            to_del.append(f)
    if to_del:
        bmesh.ops.delete(bm, geom=to_del, context="FACES")
        _clean_degenerate_faces(bm)

    # Add finished Matter white doorway jambs strictly recessed inside outer bodywork (|x| <= 0.738)
    for sgn in (-1.0, 1.0):
        # Front A-pillar hinge jamb
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.704, 0.65, -0.19), (0.068, 0.032, 0.56), CK_WHITE)
        # Rear B-pillar striker jamb + chrome striker loop
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.704, -0.57, -0.18), (0.068, 0.032, 0.58), CK_WHITE)
        _add_box_mat(bm, uv, ck_idx, (sgn * 0.732, -0.568, -0.04), (0.020, 0.018, 0.030), CK_ALLOY_LATCH)

    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()


def offset_inner_glass_inward(offset_m=0.005):
    """Push ALL ap2glidf (inner glass) vertices inward by 5 mm toward cabin centerline so
    ap2glodf and ap2glidf never Z-fight under depth_write=true rendering."""
    center = Vector((0.0, -0.20, 0.18))
    for name in ("carrosserie_07", "porte_g", "porte_d", "carrosserie_11"):
        obj = bpy.data.objects.get(name)
        if obj is None or obj.type != "MESH":
            continue
        inner_slots = {i for i, m in enumerate(obj.data.materials) if m and m.name == "ap2glidf"}
        if not inner_slots:
            continue
        mw = obj.matrix_world
        inv_mw = mw.inverted()
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        verts_to_move = {v for f in bm.faces if f.material_index in inner_slots for v in f.verts}
        for v in verts_to_move:
            wp = mw @ v.co
            inward = (center - wp)
            if inward.length > 1e-4:
                wp = wp + inward.normalized() * offset_m
                v.co = inv_mw @ wp
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.update()


def thicken_hood_and_tailgate(engine_mat):
    """Give carrosserie_09 (hood) and carrosserie_11 (tailgate) real 3D thickness so no
    reversed exterior livery is ever visible underneath."""
    # 1. Hood (carrosserie_09): 1.8 cm thick stamped inner white liner + X-ribs + latch striker
    hood = bpy.data.objects.get("carrosserie_09")
    if hood is not None:
        inv_h = hood.matrix_world.inverted()
        eng_idx = _ensure_material_slot(hood, engine_mat)
        body_slots = {i for i, m in enumerate(hood.data.materials) if m and m.name == "ap2dbodf"}
        bm = bmesh.new()
        bm.from_mesh(hood.data)
        uv = bm.loops.layers.uv.active or bm.loops.layers.uv.new("UVMap")
        outer = [f for f in bm.faces if f.material_index in body_slots]
        _add_shell_thickness(
            bm, uv, outer,
            offset_vec=Vector((0.0, 0.0, -0.022)),
            mat_idx=eng_idx,
            inner_uv=UV_BAY_WHITE,
            edge_uv=UV_BAY_WHITE,
            shrink=0.025,
            inv_mw=inv_h,
        )
        # Under-hood stiffening ribs & vent baffle & front chrome latch striker (strictly below liner)
        _add_box_mat(bm, uv, eng_idx, (0.0, 1.32, -0.008), (0.58, 0.040, 0.012), UV_BAY_WHITE, rot_euler=(-0.26, 0.0, 0.35), inv_mw=inv_h)
        _add_box_mat(bm, uv, eng_idx, (0.0, 1.32, -0.008), (0.58, 0.040, 0.012), UV_BAY_WHITE, rot_euler=(-0.26, 0.0, -0.35), inv_mw=inv_h)
        _add_box_mat(bm, uv, eng_idx, (0.0, 1.48, -0.042), (0.28, 0.16, 0.012), UV_ECU_BLACK, rot_euler=(-0.28, 0.0, 0.0), inv_mw=inv_h)
        _add_box_mat(bm, uv, eng_idx, (0.0, 1.74, -0.130), (0.055, 0.025, 0.026), UV_STRUT_CHROME, inv_mw=inv_h)
        bm.to_mesh(hood.data)
        bm.free()
        hood.data.update()

    # 2. Tailgate (carrosserie_11): 3.5 cm thick lower inner hatch + dark trim + latch striker
    tail = bpy.data.objects.get("carrosserie_11")
    ck_mat = bpy.data.materials.get("ap2cockpit")
    if tail is not None and ck_mat is not None:
        inv_t = tail.matrix_world.inverted()
        ck_idx = _ensure_material_slot(tail, ck_mat)
        body_slots = {i for i, m in enumerate(tail.data.materials) if m and m.name == "ap2dbodf"}
        mw = tail.matrix_world
        bm = bmesh.new()
        bm.from_mesh(tail.data)
        uv = bm.loops.layers.uv.active or bm.loops.layers.uv.new("UVMap")
        lower_outer = [
            f for f in bm.faces
            if f.material_index in body_slots
            and all((mw @ v.co).z < 0.23 for v in f.verts)
        ]
        _add_shell_thickness(
            bm, uv, lower_outer,
            offset_vec=Vector((0.0, 0.036, 0.0)),
            mat_idx=ck_idx,
            inner_uv=CK_WHITE,
            edge_uv=CK_WHITE,
            shrink=0.020,
            inv_mw=inv_t,
        )
        # Inner charcoal tailgate trim panel & rear latch catch
        _add_box_mat(bm, uv, ck_idx, (0.0, -1.80, -0.02), (0.96, 0.018, 0.24), CK_CARBON, inv_mw=inv_t)
        _add_box_mat(bm, uv, ck_idx, (0.0, -1.84, -0.145), (0.065, 0.025, 0.028), CK_ALLOY_LATCH, inv_mw=inv_t)
        bm.to_mesh(tail.data)
        bm.free()
        tail.data.update()


def build_gas_struts(mat):
    """Build 4 pairs of unit-length (0.0 -> 1.0) telescoping gas struts along local +Y.
    When exported by car_sdk.py (forward_axis=Z, up_axis=Y), local +Y maps to Rust +Z!
    Rust scales rest.z by the exact physical cylinder/rod length along anchor->anchor.
    """
    specs = [
        ("verin_capot_g_corps", 0.0085, UV_STRUT_BODY, True),
        ("verin_capot_g_tige",  0.0045, UV_STRUT_CHROME, False),
        ("verin_capot_d_corps", 0.0085, UV_STRUT_BODY, True),
        ("verin_capot_d_tige",  0.0045, UV_STRUT_CHROME, False),
        ("verin_hayon_g_corps", 0.0085, UV_STRUT_BODY, True),
        ("verin_hayon_g_tige",  0.0045, UV_STRUT_CHROME, False),
        ("verin_hayon_d_corps", 0.0085, UV_STRUT_BODY, True),
        ("verin_hayon_d_tige",  0.0045, UV_STRUT_CHROME, False),
    ]
    created = []
    for name, radius, uv_box, is_body in specs:
        old = bpy.data.objects.get(name)
        if old is not None:
            bpy.data.objects.remove(old, do_unlink=True)
        bm = bmesh.new()
        uv = bm.loops.layers.uv.new("UVMap")
        # Unit-length shaft from y=0.0 to y=1.0
        add_tube(bm, uv, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), radius, 6, uv_box, cap=True)
        # Small ball-joint mounting eyelet at origin (y=0.0..0.04)
        add_tube(bm, uv, (-0.010, 0.0, 0.0), (0.010, 0.0, 0.0), radius * 1.25, 6, UV_STRUT_BODY if is_body else UV_ECU_BLACK, cap=True)
        mesh = bpy.data.meshes.new(name)
        bm.to_mesh(mesh)
        bm.free()
        mesh.materials.append(mat)
        mesh.update()
        obj = bpy.data.objects.new(name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        created.append(obj)
    return created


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

    def shoot(filename, pos, target, lens=35.0):
        cam_data.lens = lens
        cam_obj.location = Vector(pos)
        direction = Vector(target) - cam_obj.location
        cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = str(render_dir / filename)
        bpy.ops.render.render(write_still=True)

    struts = [bpy.data.objects.get(n) for n in (
        "verin_capot_g_corps", "verin_capot_g_tige", "verin_capot_d_corps", "verin_capot_d_tige",
        "verin_hayon_g_corps", "verin_hayon_g_tige", "verin_hayon_d_corps", "verin_hayon_d_tige",
    )]
    saved_struts = [(s, s.matrix_world.copy()) for s in struts if s]
    for s in struts:
        if s:
            s.hide_render = True

    def place_strut_pair(body_name, rod_name, a, b, nom_cyl=0.30):
        delta = b - a
        dist = delta.length
        if dist < 0.05:
            return
        d = delta / dist
        cyl_len = min(nom_cyl, dist * 0.94)
        rod_len = max(0.02, min(dist * 0.94, dist - cyl_len + 0.035))
        for nm, start, axis, length in ((body_name, a, d, cyl_len), (rod_name, b, -d, rod_len)):
            o = bpy.data.objects.get(nm)
            if o is None:
                continue
            o.hide_render = False
            rot = Vector((0.0, 1.0, 0.0)).rotation_difference(axis).to_matrix().to_4x4()
            o.matrix_world = Matrix.Translation(start) @ rot @ Matrix.Diagonal((1.0, length, 1.0, 1.0))

    # 1. Closed exterior left & right side profiles + underbody flat-floor view
    shoot("206_closed_left.png", (-3.1, 0.2, 0.35), (0.0, 0.0, 0.0), lens=42.0)
    shoot("206_closed_right.png", (3.1, 0.2, 0.35), (0.0, 0.0, 0.0), lens=42.0)
    shoot("206_underbody_flatfloor.png", (-1.8, -1.8, -1.65), (0.0, 0.0, -0.55), lens=34.0)

    # 2. Open left door showing tight rollcage & real continuous floorpan
    door_l = bpy.data.objects.get("porte_g")
    mir_l = bpy.data.objects.get("retroviseur_g")
    saved_d = [(o, o.matrix_world.copy()) for o in (door_l, mir_l) if o]
    if door_l:
        dp = Vector((-0.80, 0.68, -0.10))
        rot_d = Matrix.Translation(dp) @ Matrix.Rotation(math.radians(-56.0), 4, "Z") @ Matrix.Translation(-dp)
        door_l.matrix_world = rot_d @ door_l.matrix_world
        if mir_l:
            mir_l.matrix_world = rot_d @ mir_l.matrix_world
    shoot("206_door_open_cabin.png", (-2.4, -1.5, 0.55), (-0.3, 0.0, -0.05), lens=36.0)
    for o, m in saved_d:
        o.matrix_world = m

    # 4. Open hood + live hood struts
    hood = bpy.data.objects.get("carrosserie_09")
    saved_h = hood.matrix_world.copy() if hood else None
    if hood:
        hp = Vector((0.0, 0.816, 0.161))
        rot_h = Matrix.Translation(hp) @ Matrix.Rotation(math.radians(52.0), 4, "X") @ Matrix.Translation(-hp)
        hood.matrix_world = rot_h @ hood.matrix_world
        for sgn, side in ((-1.0, "g"), (1.0, "d")):
            a = Vector((sgn * 0.50, 0.816 + 0.60, -0.142 + 0.02))
            b = rot_h @ Vector((sgn * 0.50, 0.816 + 0.34, -0.142 + 0.19))
            place_strut_pair(f"verin_capot_{side}_corps", f"verin_capot_{side}_tige", a, b, 0.30)
    shoot("206_hood_open.png", (-1.55, 2.45, 0.70), (0.0, 1.25, 0.05), lens=34.0)
    if hood and saved_h:
        hood.matrix_world = saved_h
    for s, m in saved_struts:
        s.matrix_world = m
        s.hide_render = True

    # 5. Open tailgate + wing + live tailgate struts
    tail = bpy.data.objects.get("carrosserie_11")
    wing = bpy.data.objects.get("carrosserie_12")
    saved_t = [(o, o.matrix_world.copy()) for o in (tail, wing) if o]
    if tail:
        tp = Vector((0.0, -1.219, 0.592))
        rot_t = Matrix.Translation(tp) @ Matrix.Rotation(math.radians(-62.0), 4, "X") @ Matrix.Translation(-tp)
        tail.matrix_world = rot_t @ tail.matrix_world
        if wing:
            wing.matrix_world = rot_t @ wing.matrix_world
        for sgn, side in ((-1.0, "g"), (1.0, "d")):
            a = Vector((sgn * 0.56, -1.219 - 0.42, -0.163 + 0.28))
            b = rot_t @ Vector((sgn * 0.56, -1.219 - 0.22, -0.163 + 0.52))
            place_strut_pair(f"verin_hayon_{side}_corps", f"verin_hayon_{side}_tige", a, b, 0.30)
    shoot("206_tailgate_open.png", (-1.85, -2.95, 0.85), (0.0, -1.45, 0.25), lens=36.0)

    # Restore exact rest transforms before saving!
    for o, m in saved_t:
        o.matrix_world = m
    for s, m in saved_struts:
        s.matrix_world = m
        s.hide_render = False

    bpy.data.objects.remove(cam_obj, do_unlink=True)
    bpy.data.cameras.remove(cam_data, do_unlink=True)


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--renders", type=Path, default=None)
    parser.add_argument("--save-as", type=Path, default=None)
    args = parser.parse_args(argv)

    with tempfile.TemporaryDirectory(prefix="206-engine-") as tmp:
        atlas_path = Path(tmp) / "ap2engine.png"
        generate_engine_atlas(atlas_path)
        mat = make_engine_material(atlas_path)

        clean_fake_underhood_and_trunk()
        split_detachable_panels()
        move_inner_rear_window_to_tailgate()
        bisect_and_extract_door_windows()
        offset_inner_glass_inward(0.005)
        thicken_doors_and_add_cards()
        clean_cockpit_door_cards_and_add_jambs()
        thicken_hood_and_tailgate(mat)
        bay = build_engine_bay(mat)
        struts = build_gas_struts(mat)

        def tri_count(obj):
            return sum(len(p.vertices) - 2 for p in obj.data.polygons)

        bay_t = tri_count(bay)
        strut_t = sum(tri_count(o) for o in struts)
        total = sum(tri_count(o) for o in bpy.data.objects if o.type == "MESH")
        print(
            f"206 WRC engine bay & 3D openings built: moteur_baie={bay_t} tris, "
            f"verins={strut_t} tris (total_car={total} tris)"
        )

        if args.save_as is not None:
            bpy.ops.wm.save_as_mainfile(filepath=str(args.save_as.resolve()))
        else:
            bpy.ops.wm.save_mainfile()
        if args.renders is not None:
            render_previews(args.renders)


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
