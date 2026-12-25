"""Create a Blender vehicle template or export a vehicle SDK package."""

import argparse
import json
from math import pi
from pathlib import Path
import re
import shutil
import sys
import uuid

import bpy
from mathutils import Matrix, Vector


WHEELS = ("roue_1", "roue_2", "roue_3", "roue_4")
ROOT = Path(__file__).resolve().parent.parent


def game_point(blender_point):
    x, y, z = blender_point
    return [-x, z, y]


def material(name, color):
    data = bpy.data.materials.new(name)
    data.diffuse_color = (*color, 1.0)
    if data.node_tree is None:
        data.use_nodes = True
    shader = next(node for node in data.node_tree.nodes if node.type == "BSDF_PRINCIPLED")
    shader.inputs["Base Color"].default_value = (*color, 1.0)
    return data


def make_template(filepath):
    if filepath.exists():
        raise ValueError(f"Fichier déjà présent : {filepath}")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    body = material("carrosserie", (0.32, 0.46, 0.23))
    rubber = material("pneu", (0.05, 0.05, 0.05))
    bpy.ops.mesh.primitive_cube_add(location=(0, 0, 0.53))
    shell = bpy.context.object
    shell.name = "carrosserie"
    shell.scale = (0.58, 1.68, 0.20)
    shell.data.materials.append(body)
    positions = [(-0.70, 1.10), (0.70, 1.10), (-0.70, -1.10), (0.70, -1.10)]
    for name, (x, y) in zip(WHEELS, positions):
        bpy.ops.mesh.primitive_cylinder_add(
            vertices=24, radius=0.29, depth=0.18, location=(x, y, 0.29),
            rotation=(0, 1.5707963267948966, 0),
        )
        wheel = bpy.context.object
        wheel.name = name
        wheel.data.materials.append(rubber)
    filepath.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(filepath))


def prepare_206(filepath):
    if filepath.exists():
        raise ValueError(f"Fichier déjà présent : {filepath}")
    scene = bpy.context.scene
    wheels = [scene.objects.get(name) for name in WHEELS]
    if any(wheel is None or wheel.type != "MESH" for wheel in wheels):
        raise ValueError("Il faut ouvrir l’export Blender original de la 206")

    turn = Matrix.Rotation(pi / 2, 4, "Z")
    boxes = [[Vector(corner) for corner in wheel.bound_box] for wheel in wheels]
    pivots = [sum((turn @ wheel.matrix_world @ corner for corner in box), Vector()) / 8
              for wheel, box in zip(wheels, boxes)]
    if not (pivots[0].x < 0 < pivots[1].x and pivots[2].x < 0 < pivots[3].x
            and min(p.y for p in pivots[:2]) > max(p.y for p in pivots[2:])):
        raise ValueError("Repère ou ordre des roues inattendu dans l’export de la 206")
    exhaust_vertices = set()
    for obj in scene.objects:
        if obj.type != "MESH":
            continue
        obj.matrix_world = turn @ obj.matrix_world
        if obj in wheels:
            pivot = pivots[wheels.index(obj)]
            obj.data.transform(Matrix.Translation(-(obj.matrix_world.inverted() @ pivot)))
            obj.location = pivot
        for face in obj.data.polygons:
            material = obj.data.materials[face.material_index]
            if material and material.name == "echappement_origine":
                exhaust_vertices.update(tuple(obj.matrix_world @ obj.data.vertices[i].co)
                                        for i in face.vertices)
    if not exhaust_vertices:
        raise ValueError("Embout d’échappement absent de l’export de la 206")
    exhaust = bpy.data.objects.new("echappement", None)
    scene.collection.objects.link(exhaust)
    exhaust.location = sum(map(Vector, sorted(exhaust_vertices)), Vector()) / len(exhaust_vertices)
    exhaust.empty_display_size = 0.05
    scene.unit_settings.system = "METRIC"
    filepath.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(filepath))


def copy_packed_textures(meshes, staging):
    materials = {slot.material for obj in meshes for slot in obj.material_slots if slot.material}
    images = {node.image for material in materials if material.node_tree
              for node in material.node_tree.nodes if node.type == "TEX_IMAGE" and node.image}
    for image in sorted(images, key=lambda image: image.name):
        if not image.packed_file:
            continue
        if len(image.packed_files) != 1:
            raise ValueError(f"Texture empaquetée à plusieurs fichiers : {image.name}")
        name = bpy.path.basename(image.filepath)
        if not name or name in {".", "..", "model.obj", "model.mtl", "car.json", "suspension.json"}:
            raise ValueError(f"Nom de texture empaquetée invalide : {image.name}")
        destination = staging / name
        data = image.packed_file.data
        if destination.exists() and destination.read_bytes() != data:
            raise ValueError(f"Deux textures différentes utilisent le nom {name}")
        destination.write_bytes(data)


CUSTOM_CAR_STRIP_FIELDS = (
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
)


def strip_profile_for_custom_car(profile):
    profile["underbody_clearance_m"] += profile.pop("body_offset_m", 0.0)
    for field in CUSTOM_CAR_STRIP_FIELDS:
        profile.pop(field, None)
    profile["chassis"].pop("steering_compliance_scale", None)
    profile["installed_sound"] = None
    return profile


def export_package(id_, name, base_dir, cars_root, keep_profile=False):
    if not re.fullmatch(r"[a-z0-9_-]+", id_):
        raise ValueError("Identifiant attendu : a-z, 0-9, tiret ou soulignement")
    if not name.strip():
        raise ValueError("Le nom de la voiture est vide")
    filepath = cars_root / id_
    if filepath.exists():
        raise ValueError(f"Dossier déjà présent : {filepath}")
    scene = bpy.context.scene
    meshes = [obj for obj in bpy.context.view_layer.objects if obj.type == "MESH"]
    by_name = {obj.name: obj for obj in meshes}
    for name_ in WHEELS:
        if name_ not in by_name:
            raise ValueError(f"Maillage manquant : {name_}")
    if len(meshes) <= len(WHEELS):
        raise ValueError("Maillage de carrosserie manquant")
    for obj in meshes:
        if not obj.data.uv_layers:
            raise ValueError(f"UV manquantes : {obj.name}")
        if obj.hide_get() or obj.hide_select:
            raise ValueError(f"Rendre le maillage visible et sélectionnable : {obj.name}")
    if scene.unit_settings.scale_length != 1.0:
        raise ValueError("Utiliser une échelle de 1 mètre par unité Blender")
    profile = json.loads((base_dir / "car.json").read_text(encoding="utf-8"))
    if not keep_profile:
        strip_profile_for_custom_car(profile)
    profile.update(
        name=name, model={"type": "obj"},
        wheel_centers_m=[game_point(by_name[wheel].matrix_world.translation) for wheel in WHEELS],
    )
    exhaust = scene.objects.get("echappement")
    profile["exhaust_m"] = game_point(exhaust.matrix_world.translation) if exhaust else None
    cars_root.mkdir(parents=True, exist_ok=True)
    # Export into a sibling directory so an interrupted export cannot expose a partial pack.
    # Avoid tempfile.TemporaryDirectory, which applies 0o700 non-inheriting ACLs on Windows.
    scratch = cars_root / f".car-sdk-{uuid.uuid4().hex[:8]}"
    scratch.mkdir()
    try:
        staging = scratch / id_
        staging.mkdir()
        previous_selection = tuple(bpy.context.selected_objects)
        previous_active = bpy.context.view_layer.objects.active
        try:
            bpy.ops.object.select_all(action="DESELECT")
            for obj in meshes:
                obj.select_set(True)
            result = bpy.ops.wm.obj_export(
                filepath=str(staging / "model.obj"), export_selected_objects=True,
                forward_axis="Z", up_axis="Y", export_materials=True, export_normals=True,
                export_uv=True, export_triangulated_mesh=True, path_mode="COPY",
            )
            if "FINISHED" not in result:
                raise RuntimeError("L'export Wavefront a échoué")
        finally:
            bpy.ops.object.select_all(action="DESELECT")
            for obj in previous_selection:
                obj.select_set(True)
            bpy.context.view_layer.objects.active = previous_active
        copy_packed_textures(meshes, staging)
        shutil.copyfile(base_dir / "suspension.json", staging / "suspension.json")
        (staging / "car.json").write_text(
            json.dumps(profile, ensure_ascii=False, indent=2) + "\n", encoding="utf-8",
        )
        staging.rename(filepath)
    finally:
        shutil.rmtree(scratch, ignore_errors=True)
    print(f"Dossier SDK : {filepath}")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    template = actions.add_parser("template")
    template.add_argument("filepath", type=Path)
    prepare = actions.add_parser("prepare-206")
    prepare.add_argument("filepath", type=Path)
    export = actions.add_parser("export")
    export.add_argument("id")
    export.add_argument("name")
    source = export.add_mutually_exclusive_group()
    source.add_argument("--base", default="stratos")
    source.add_argument("--profile", type=Path)
    export.add_argument("--cars", type=Path, default=ROOT / "cars")
    args = parser.parse_args(argv)
    if args.action == "template":
        make_template(args.filepath.resolve())
    elif args.action == "prepare-206":
        prepare_206(args.filepath.resolve())
    else:
        if not re.fullmatch(r"[a-z0-9_-]+", args.base):
            raise ValueError("Identifiant du profil de départ invalide")
        base_dir = args.profile.resolve() if args.profile else ROOT / "cars" / args.base
        export_package(args.id, args.name, base_dir, args.cars.resolve(),
                       keep_profile=args.profile is not None)


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
