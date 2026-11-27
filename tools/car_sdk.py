"""Create a Blender vehicle template or export a vehicle SDK package."""

import argparse
import json
from pathlib import Path
import re
import shutil
import sys
import tempfile

import bpy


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


def export_package(id_, name, base, cars_root):
    if not re.fullmatch(r"[a-z0-9_-]+", id_) or id_ == "206":
        raise ValueError("Identifiant attendu : a-z, 0-9, tiret ou soulignement")
    if not name.strip():
        raise ValueError("Le nom de la voiture est vide")
    if not re.fullmatch(r"[a-z0-9_-]+", base):
        raise ValueError("Identifiant du profil de départ invalide")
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
    base_dir = ROOT / "cars" / base
    profile = json.loads((base_dir / "car.json").read_text(encoding="utf-8"))
    body_offset = profile.pop("body_offset_m", 0.0)
    if body_offset:
        profile["underbody_clearance_m"] += body_offset
    profile.pop("body_visual_offset_m", None)
    profile.pop("rear_fender_visual_lift_m", None)
    profile.update(
        name=name, model={"type": "obj"},
        installed_sound=None,
        wheel_centers_m=[game_point(by_name[wheel].matrix_world.translation) for wheel in WHEELS],
    )
    exhaust = scene.objects.get("echappement")
    profile["exhaust_m"] = game_point(exhaust.matrix_world.translation) if exhaust else None
    cars_root.mkdir(parents=True, exist_ok=True)
    # Export into a sibling directory so an interrupted export cannot expose a partial pack.
    with tempfile.TemporaryDirectory(prefix=".car-sdk-", dir=cars_root) as scratch:
        staging = Path(scratch) / id_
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
        shutil.copyfile(base_dir / "suspension.json", staging / "suspension.json")
        (staging / "car.json").write_text(
            json.dumps(profile, ensure_ascii=False, indent=2) + "\n", encoding="utf-8",
        )
        staging.rename(filepath)
    print(f"Dossier SDK : {filepath}")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="action", required=True)
    template = actions.add_parser("template")
    template.add_argument("filepath", type=Path)
    export = actions.add_parser("export")
    export.add_argument("id")
    export.add_argument("name")
    export.add_argument("--base", default="stratos")
    export.add_argument("--cars", type=Path, default=ROOT / "cars")
    args = parser.parse_args(argv)
    if args.action == "template":
        make_template(args.filepath.resolve())
    else:
        export_package(args.id, args.name, args.base, args.cars.resolve())


if __name__ == "__main__":
    main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
