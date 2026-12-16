"""Shared procedural 512x512 atlas, PNG writer, and Blender bmesh helpers.

Used by tools/build_206_interior.py and tools/build_206_engine_and_panels.py.
Pure-Python utilities (tile_uv, clamp_u8, noise, AtlasBuffer) can be imported
and unit-tested without Blender (`bpy`).
"""

from pathlib import Path
import struct
import zlib

ATLAS_SIZE = 512
TILE = 128


def tile_uv(col: int, row: int, pad: float = 0.015) -> tuple[float, float, float, float]:
    """Return (u0, v0, u1, v1) for tile (col in 0..3, row in 0..3 from bottom)."""
    u0 = col * 0.25 + pad
    u1 = (col + 1) * 0.25 - pad
    v0 = row * 0.25 + pad
    v1 = (row + 1) * 0.25 - pad
    return (u0, v0, u1, v1)


def clamp_u8(v: float) -> int:
    return max(0, min(255, int(round(v))))


def noise(x: int, y: int) -> float:
    n = (x * 374761393 + y * 668265263) ^ (x * y * 1274126177)
    n = (n ^ (n >> 13)) * 1274126177
    return ((n ^ (n >> 16)) & 255) / 255.0 - 0.5


def encode_rgba_png(width: int, height: int, rgba_buf: bytes | bytearray) -> bytes:
    """Encode an RGBA8888 buffer (top-to-bottom rows) to PNG bytes using stdlib zlib."""
    def chunk(ctype: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(ctype + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + ctype + data + struct.pack(">I", crc)

    raw = bytearray()
    stride = width * 4
    for py in range(height):
        raw.append(0)
        raw.extend(rgba_buf[py * stride:(py + 1) * stride])

    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(bytes(raw), 6))
        + chunk(b"IEND", b"")
    )


class AtlasBuffer:
    """4x4 tiled RGBA atlas buffer (default 512x512, 128x128 per tile)."""

    def __init__(self, size: int = ATLAS_SIZE, tile: int = TILE):
        self.width = size
        self.height = size
        self.tile = tile
        self.grid = size // tile
        self.buf = bytearray(size * size * 4)

    def set_px(self, px: int, py: int, r: float, g: float, b: float, a: float = 255) -> None:
        if 0 <= px < self.width and 0 <= py < self.height:
            idx = (py * self.width + px) * 4
            self.buf[idx] = clamp_u8(r)
            self.buf[idx + 1] = clamp_u8(g)
            self.buf[idx + 2] = clamp_u8(b)
            self.buf[idx + 3] = clamp_u8(a)

    def fill_tile(self, col: int, row_from_bottom: int, fn) -> None:
        x0 = col * self.tile
        y0 = (self.grid - 1 - row_from_bottom) * self.tile
        for ly in range(self.tile):
            for lx in range(self.tile):
                r, g, b = fn(lx, ly)
                self.set_px(x0 + lx, y0 + ly, r, g, b, 255)

    def to_png_bytes(self) -> bytes:
        return encode_rgba_png(self.width, self.height, self.buf)

    def write_png(self, filepath: Path) -> None:
        Path(filepath).write_bytes(self.to_png_bytes())


# ---------------------------------------------------------------------------
# Blender-side helpers (imported lazily so pure-Python tests run without bpy)
# ---------------------------------------------------------------------------

def make_packed_atlas_material(
    mat_name: str,
    image_name: str,
    image_path: Path,
    roughness: float = 0.55,
):
    import bpy

    old = bpy.data.materials.get(mat_name)
    if old is not None:
        bpy.data.materials.remove(old, do_unlink=True)
    old_img = bpy.data.images.get(image_name)
    if old_img is not None:
        bpy.data.images.remove(old_img, do_unlink=True)

    img = bpy.data.images.load(str(image_path))
    img.name = image_name
    img.pack()

    mat = bpy.data.materials.new(mat_name)
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    bsdf = next(n for n in nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Roughness"].default_value = roughness
    tex = nodes.new("ShaderNodeTexImage")
    tex.image = img
    links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    return mat


def set_face_uv(face, uv_layer, uv_box) -> None:
    u0, v0, u1, v1 = uv_box
    coords = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    for i, loop in enumerate(face.loops):
        loop[uv_layer].uv = coords[i % 4]


def add_box(bm, uv_layer, center, size, uv_box, rot_euler=(0.0, 0.0, 0.0)):
    import bmesh
    from mathutils import Matrix, Vector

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
            set_face_uv(f, uv_layer, uv_box)
    return verts


def add_tube(bm, uv_layer, p0, p1, radius, segments, uv_box, cap=True):
    import bmesh
    from mathutils import Matrix, Vector

    v0 = Vector(p0)
    v1 = Vector(p1)
    delta = v1 - v0
    length = delta.length
    if length < 1e-5:
        return set()
    mid = (v0 + v1) * 0.5
    z_axis = delta.normalized()
    quat = Vector((0.0, 0.0, 1.0)).rotation_difference(z_axis)
    mat = Matrix.Translation(mid) @ quat.to_matrix().to_4x4()
    res = bmesh.ops.create_cone(
        bm,
        cap_ends=cap,
        cap_tris=False,
        segments=segments,
        radius1=radius,
        radius2=radius,
        depth=length,
        matrix=mat,
    )
    verts = set(res["verts"])
    for f in bm.faces:
        if all(v in verts for v in f.verts):
            set_face_uv(f, uv_layer, uv_box)
    return verts
