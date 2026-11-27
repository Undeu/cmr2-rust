"""Create, inspect and export original Colline Macré stages in Blender."""

import argparse
import json
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import zlib

import bpy
from mathutils import Vector


COLLECTIONS = {"terrain": "Terrain", "scenery": "Décor", "collision": "Collision"}
ROUTE = "Tracé SDK"
VERSION = 1


def blender_point(point):
    x, y, z = point
    return x, -z, y


def world_point(point):
    x, y, z = point
    return [x, z, -y]


def collection(name):
    result = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(result)
    return result


def make_material(layer, folder):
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
    obj = bpy.data.objects.new(name, None)
    group.objects.link(obj)
    obj.location = blender_point(point)
    obj.empty_display_size = size
    obj.hide_render = True
    return obj


def save_scene(stage, folder, output):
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
    # The editable empties carry the actual route, and the curve is a visual guide.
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
    # Small original texture in PNG, with no external image dependency.
    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data)))

    data = b"".join(b"\0" + b"".join(
        bytes((70 + (x * 7 + y * 13) % 33,) * 3) for x in range(16)
    ) for y in range(16))
    image = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 16, 16, 8, 2, 0, 0, 0))
    image += chunk(b"IDAT", zlib.compress(data)) + chunk(b"IEND", b"")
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
        with (folder / "stage.json").open("w", encoding="utf-8") as file:
            json.dump(stage, file, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        subprocess.run([str(engine), "--check-map", str(folder)], check=True)
        folder.rename(output)
    print(f"Dossier SDK Map créé : {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    actions.add_parser("template").add_argument("blend", type=Path)
    opening = actions.add_parser("open")
    opening.add_argument("folder", type=Path)
    opening.add_argument("blend", type=Path)
    exporting = actions.add_parser("export")
    exporting.add_argument("folder", type=Path)
    exporting.add_argument("--engine", type=Path, default=(
        Path(__file__).resolve().parents[1] / "target" / "release" / "cmr2-import.exe"))
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    if args.action in ("template", "open") and args.blend.exists():
        raise FileExistsError(args.blend)
    if args.action == "open":
        folder = args.folder.resolve()
        with (folder / "stage.json").open(encoding="utf-8") as file:
            save_scene(json.load(file), folder, args.blend.resolve())
    elif args.action == "template":
        template(args.blend.resolve())
    else:
        export(args.folder.resolve(), args.engine.resolve())


if __name__ == "__main__":
    main()
