use std::collections::HashMap;
use std::io::Cursor;
use std::path::Path;

use glam::Vec3Swizzles;
use image_dds::{ddsfile::Dds, image_from_dds};

use crate::drive::damage::{ShellDeformation, ShellLayer, VehicleArchitecture};
use crate::drive::obstacles::{CarCollider, PartMount};
use crate::drive::panels::{PanelId, StrutRole};
use crate::drive::suspension::Axles;
use crate::drive::texture_mask::{TextureMask, TexturedVertex};
use crate::drive::vehicle::Package;
use crate::gfx::{
    Color, FilterMode, Image, Mat4, Material, Mesh, StaticMesh, Texture2D, Vec2, Vec3, Vertex,
    WHITE, draw_mesh, draw_mesh_indexed_with_prev_model, draw_mesh_with_prev_model,
    draw_static_mesh_with_prev_model, gl_use_default_material, gl_use_material, vec2, vec3,
};
#[cfg(test)]
use crate::car_materials;
use crate::{CarMaterials, Result, car, decode};

use super::cockpit::{CockpitControl, CockpitControlKind};
pub(super) fn part_spec_strength(part: &Part) -> f32 {
    if part.mount.wheel.is_some()
        || part.strut_role.is_some()
        || part.layer != ShellLayer::Exterior
    {
        return 0.0;
    }
    match part.alpha {
        Alpha::Opaque => 0.28,
        Alpha::Glass => 0.55,
        Alpha::BrokenGlass => 0.08,
        Alpha::Mask | Alpha::Emissive => 0.0,
    }
}

#[cfg(test)]
pub(super) const MODELS_206: [(&str, CarPartsKind); 3] = [
    ("206a1N.c3d", CarPartsKind::Complete),
    ("206a1L.c3d", CarPartsKind::WheelsOnly),
    ("206a1S.c3d", CarPartsKind::WheelsOnly),
];

pub(in crate::drive) fn wheel_variant(tires: crate::drive::Tires) -> usize {
    use crate::drive::Tires;
    match tires {
        Tires::DryTarmac | Tires::WetTarmac => 1,
        Tires::Snow => 2,
        _ => 0,
    }
}

pub(in crate::drive) struct CarGeometry {
    pub axles: Axles,
    pub architecture: VehicleArchitecture,
    pub(in crate::drive) collider: CarCollider,
    pub(in crate::drive) damage: Option<crate::drive::damage::DamageSpec>,
    pub(in crate::drive) panels: Option<crate::drive::panels::PanelsSpec>,
    pub(super) exhaust_position: Option<Vec3>,
    pub(super) installed_exhaust: Option<String>,
    pub(super) cin_stem: Option<String>,
    pub(super) parts: Vec<PartGeometry>,
}

#[cfg(test)]
impl CarGeometry {
    pub fn panel_triangle_count(&self, pid: PanelId) -> usize {
        self.parts
            .iter()
            .filter(|p| p.panel_id == Some(pid))
            .map(|p| p.indices.len() / 3)
            .sum()
    }

    pub(in crate::drive) fn body_positions(&self) -> Vec<(Vec3, ShellLayer)> {
        self.parts
            .iter()
            .filter(|part| part.mount.wheel.is_none())
            .flat_map(|part| {
                let layer = part.layer;
                part.vertices.iter().map(move |v| (v.position, layer))
            })
            .collect()
    }
}

pub(super) struct PartGeometry {
    pub(super) vertices: Vec<Vertex>,
    pub(super) indices: Vec<u16>,
    pub(super) texture: String,
    pub(super) tint: Color,
    pub(super) alpha: Alpha,
    pub(super) layer: ShellLayer,
    pub(super) control_kind: Option<CockpitControlKind>,
    pub(super) panel_id: Option<PanelId>,
    pub(super) strut_role: Option<StrutRole>,
    pub(super) mount: PartMount,
}

pub(in crate::drive) struct CarParts {
    pub(super) meshes: Vec<PartGeometry>,
    pub(super) centers: [Vec3; 4],
    pub(super) radii: [f32; 4],
    pub(super) widths: [f32; 4],
}

#[derive(Clone, Copy)]
pub(super) enum CarPartsKind {
    Complete,
    WheelsOnly,
}

pub(super) struct Part {
    pub(super) local: Vec<Vertex>,
    pub(super) rest_positions: Vec<Vec3>,
    pub(super) rest_normals: Vec<Vec3>,
    pub(super) shell_nodes: Vec<usize>,
    pub(super) tint: Color,
    pub(super) texture_name: String,
    pub(super) mesh: Mesh,
    pub(super) static_mesh: Option<StaticMesh>,
    pub(super) flex_dirty: bool,
    pub(super) opaque_frame_indices: Vec<u16>,
    pub(super) cockpit_indices: Vec<u16>,
    pub(super) cockpit_opaque_frame_indices: Vec<u16>,
    pub(super) alpha: Alpha,
    pub(super) layer: ShellLayer,
    pub(super) cockpit_control: Option<CockpitControl>,
    pub(super) panel_id: Option<PanelId>,
    pub(super) strut_role: Option<StrutRole>,
    pub(super) mount: PartMount,
}

impl Part {
    pub(super) fn load(mut part: PartGeometry, textures: &HashMap<String, Texture2D>) -> Result<Self> {
        if part.alpha == Alpha::Glass && part.texture.ends_with("glidf") {
            // Separate coplanar inner glass from outer glass by 3 mm to prevent Z-fighting.
            for v in &mut part.vertices {
                let inward = (vec3(0.0, v.position.y * 0.5, 0.0) - v.position).normalize_or_zero();
                v.position += inward * 0.003;
            }
        }
        let texture = if part.texture.is_empty() {
            None
        } else {
            Some(
                textures
                    .get(&part.texture)
                    .ok_or_else(|| format!("Texture absente : {}", part.texture))?
                    .clone(),
            )
        };
        let rest_positions: Vec<Vec3> = part.vertices.iter().map(|v| v.position).collect();
        let rest_normals: Vec<Vec3> = part.vertices.iter().map(|v| v.normal).collect();
        let cockpit_control = part
            .control_kind
            .and_then(|kind| CockpitControl::from_positions(kind, &rest_positions));
        let static_mesh = if part.mount.wheel.is_some() && !part.indices.is_empty() {
            let indices_u32: Vec<u32> = part.indices.iter().copied().map(u32::from).collect();
            Some(StaticMesh::new(&part.vertices, &indices_u32, texture.clone()))
        } else {
            None
        };
        Ok(Self {
            texture_name: part.texture,
            mesh: Mesh {
                vertices: part.vertices.clone(),
                indices: part.indices,
                texture,
            },
            static_mesh,
            flex_dirty: false,
            opaque_frame_indices: Vec::new(),
            cockpit_indices: Vec::new(),
            cockpit_opaque_frame_indices: Vec::new(),
            local: part.vertices,
            rest_positions,
            rest_normals,
            shell_nodes: Vec::new(),
            tint: part.tint,
            alpha: part.alpha,
            layer: part.layer,
            cockpit_control,
            panel_id: part.panel_id,
            strut_role: part.strut_role,
            mount: part.mount,
        })
    }
}

pub(super) use crate::gfx::AlphaMode as Alpha;

pub(super) fn dds_texture(bytes: &[u8]) -> Result<Texture2D> {
    let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
    Ok(Texture2D::from_rgba8_srgb(
        image.width().try_into()?,
        image.height().try_into()?,
        image.as_raw(),
    ))
}

pub(super) fn car_image(bytes: &[u8]) -> Result<Image> {
    if bytes.starts_with(b"DDS ") {
        let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
        Ok(Image {
            bytes: image.as_raw().to_vec(),
            width: image.width().try_into()?,
            height: image.height().try_into()?,
        })
    } else {
        Ok(Image::from_file_with_format(bytes, None)?)
    }
}

pub(super) fn car_texture(bytes: &[u8]) -> Result<Texture2D> {
    let img = car_image(bytes)?;
    Ok(Texture2D::from_image_3d(&img, false))
}

pub(in crate::drive) fn validate_car_texture(bytes: &[u8]) -> Result<()> {
    if bytes.starts_with(b"DDS ") {
        let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
        u16::try_from(image.width())?;
        u16::try_from(image.height())?;
    } else {
        Image::from_file_with_format(bytes, None)?;
    }
    Ok(())
}

#[cfg(test)]
pub(super) fn preview_parts_206<'a>(
    game: &Path,
    archive: &'a [u8],
    name: &str,
    kind: CarPartsKind,
) -> Result<(CarParts, CarMaterials<'a>)> {
    let data = decode(&game.join("Game/Cars").join(name))?;
    let model = car::export_preview_206(&data)?;
    let materials = car_materials(&model, archive)?;
    let parts = car_parts(&model.obj, &materials, true, kind, None)
        .map_err(|error| format!("{name} : {error}"))?;
    Ok((parts, materials))
}

#[cfg(test)]
pub(in crate::drive) fn load_race_206<'a>(
    game: &Path,
    archive: &'a [u8],
    tires: crate::drive::Tires,
) -> Result<(CarGeometry, CarMaterials<'a>)> {
    let (normal, complete) = MODELS_206[0];
    let data = decode(&game.join("Game/Cars").join(normal))?;
    let model = car::export_206(&data, "peugeot-206.mtl")?;
    let mut materials = car_materials(&model, archive)?;
    let variant = wheel_variant(tires);
    if variant == 0 {
        return Ok((car_geometry(&model.obj, &materials)?, materials));
    }
    let base = car_parts(&model.obj, &materials, true, complete, None)?;
    let (name, kind) = MODELS_206[variant];
    let (wheels, wheel_materials) = preview_parts_206(game, archive, name, kind)?;
    materials.textures.extend(wheel_materials.textures);
    let geometry = build_car_geometry(base, &materials, None, Some(wheels))?;
    Ok((geometry, materials))
}

pub(in crate::drive) fn alternate_wheels(obj: &[u8], mtl: &[u8]) -> Result<CarParts> {
    let materials = CarMaterials {
        mtl: mtl.to_vec(),
        textures: Default::default(),
    };
    car_parts(obj, &materials, true, CarPartsKind::WheelsOnly, None)
}

pub(in crate::drive) fn alternate_wheels_from_parsed(
    model: &crate::car::ParsedCarModel,
) -> Result<CarParts> {
    car_parts_from_parsed(model, CarPartsKind::WheelsOnly, None)
}

fn alpha_for_material(name: Option<&str>) -> Alpha {
    match name {
        Some("sdk_glass") => Alpha::Glass,
        Some(n) if n.ends_with("glidf") || n.ends_with("glodf") || n.ends_with("gladf") => {
            Alpha::Glass
        }
        Some(crate::car::EXHAUST_MATERIAL | "ap2intdf") => Alpha::Mask,
        _ => Alpha::Opaque,
    }
}

fn layer_for_name(name: &str) -> ShellLayer {
    if name.starts_with("arceau") {
        ShellLayer::Rollcage
    } else if name.starts_with("cockpit")
        || name.starts_with("volant")
        || name.starts_with("levier")
        || name.starts_with("frein_a_main")
        || name.starts_with("pedale")
        || name.starts_with("moteur")
        || name.starts_with("verin")
        || StrutRole::from_model_name(name).is_some()
    {
        ShellLayer::Interior
    } else {
        ShellLayer::Exterior
    }
}

fn control_kind_for_name(name: &str) -> Option<CockpitControlKind> {
    if name.starts_with("volant") {
        Some(CockpitControlKind::SteeringWheel)
    } else if name.starts_with("levier") {
        Some(CockpitControlKind::Shifter)
    } else if name.starts_with("frein_a_main") {
        Some(CockpitControlKind::Handbrake)
    } else if name.starts_with("pedale_embrayage") {
        Some(CockpitControlKind::ClutchPedal)
    } else if name.starts_with("pedale_frein") {
        Some(CockpitControlKind::BrakePedal)
    } else if name.starts_with("pedale_accel") {
        Some(CockpitControlKind::ThrottlePedal)
    } else {
        None
    }
}

fn finalize_car_parts(
    mut parts: Vec<PartGeometry>,
    minimum: [Vec3; 4],
    maximum: [Vec3; 4],
    kind: CarPartsKind,
) -> Result<CarParts> {
    let centers = std::array::from_fn::<_, 4, _>(|i| (minimum[i] + maximum[i]) * 0.5);
    if centers.iter().any(|center| !center.is_finite()) {
        return Err("Les objets roue_1 à roue_4 sont requis".into());
    }
    let radii = std::array::from_fn(|i| (maximum[i].y - minimum[i].y) * 0.5);
    let widths = std::array::from_fn(|i| maximum[i].x - minimum[i].x);
    if radii.iter().any(|&radius| radius <= 0.0)
        || widths.iter().any(|&width| width <= 0.0)
        || centers[0].z + centers[1].z <= centers[2].z + centers[3].z
        || centers[0].x <= centers[1].x
        || centers[2].x <= centers[3].x
    {
        return Err("Ordre ou dimensions des roues invalides (AVG, AVD, ARG, ARD)".into());
    }
    if matches!(kind, CarPartsKind::Complete)
        && !parts
            .iter()
            .any(|part| part.mount.wheel.is_none() && !part.indices.is_empty())
    {
        return Err("Carrosserie absente du modèle complet".into());
    }
    for part in &mut parts {
        if let Some(index) = part.mount.wheel {
            part.mount.pivot = centers[index];
        }
    }
    Ok(CarParts {
        meshes: parts,
        centers,
        radii,
        widths,
    })
}

pub(super) fn resolve_panel_id(
    name: &str,
    panels: Option<&crate::drive::panels::PanelsSpec>,
) -> Option<PanelId> {
    if let Some(spec) = panels.filter(|s| !s.nodes.is_empty()) {
        spec.resolve_model_name(name)
            .or_else(|| PanelId::from_model_name(name))
    } else {
        PanelId::from_model_name(name).or_else(|| PanelId::from_206_model_name(name))
    }
}

pub(super) fn car_parts_from_parsed(
    model: &crate::car::ParsedCarModel,
    kind: CarPartsKind,
    panels: Option<&crate::drive::panels::PanelsSpec>,
) -> Result<CarParts> {
    let mut minimum = [Vec3::splat(f32::INFINITY); 4];
    let mut maximum = [Vec3::splat(f32::NEG_INFINITY); 4];
    let mut parts = Vec::with_capacity(model.submeshes.len());
    for sub in &model.submeshes {
        let alpha = alpha_for_material(Some(sub.material.as_str()));
        let tint = WHITE;
        let wheel = ["roue_1", "roue_2", "roue_3", "roue_4"]
            .iter()
            .position(|&name| name == sub.name);
        let mut vertices = Vec::with_capacity(sub.positions.len());
        for ((&p, &n), &uv) in sub.positions.iter().zip(&sub.normals).zip(&sub.uvs) {
            let position = Vec3::from_array(p);
            let normal = Vec3::from_array(n);
            let uv = Vec2::from_array(uv);
            if !position.is_finite() || !normal.is_finite() || !uv.is_finite() {
                return Err(format!("Coordonnées non finies dans {}", sub.name).into());
            }
            if let Some(index) = wheel {
                minimum[index] = minimum[index].min(position);
                maximum[index] = maximum[index].max(position);
            }
            vertices.push(Vertex::lit(position, uv, tint, normal));
        }
        let panel_id = resolve_panel_id(&sub.name, panels);
        let strut_role = StrutRole::from_model_name(&sub.name);
        parts.push(PartGeometry {
            vertices,
            indices: sub.indices.clone(),
            texture: sub.texture.clone(),
            tint,
            alpha,
            layer: layer_for_name(&sub.name),
            control_kind: control_kind_for_name(&sub.name),
            panel_id,
            strut_role,
            mount: PartMount {
                wheel,
                pivot: Vec3::ZERO,
                panel: panel_id.map(PanelId::index),
            },
        });
    }
    finalize_car_parts(parts, minimum, maximum, kind)
}

pub(super) fn car_parts(
    obj: &[u8],
    source: &CarMaterials<'_>,
    legacy_axes: bool,
    kind: CarPartsKind,
    panels: Option<&crate::drive::panels::PanelsSpec>,
) -> Result<CarParts> {
    let (models, materials) =
        tobj::load_obj_buf(&mut Cursor::new(obj), &tobj::GPU_LOAD_OPTIONS, |_| {
            tobj::load_mtl_buf(&mut Cursor::new(&source.mtl))
        })?;
    let materials = materials?;
    let mut minimum = [Vec3::splat(f32::INFINITY); 4];
    let mut maximum = [Vec3::splat(f32::NEG_INFINITY); 4];
    let mut parts = Vec::new();
    for model in models {
        let mesh = model.mesh;
        let material = mesh.material_id.and_then(|id| materials.get(id));
        let texture = material
            .and_then(|material| material.diffuse_texture.clone())
            .unwrap_or_default();
        let alpha = alpha_for_material(material.map(|material| material.name.as_str()));
        let tint = material
            .and_then(|material| material.diffuse)
            .map_or(WHITE, |[r, g, b]| Color::new(r, g, b, 1.0));
        let wheel = ["roue_1", "roue_2", "roue_3", "roue_4"]
            .iter()
            .position(|&name| name == model.name);
        let to_world = |xyz: &[f32]| {
            if legacy_axes {
                vec3(xyz[1], xyz[2], xyz[0])
            } else {
                vec3(xyz[0], xyz[1], xyz[2])
            }
        };
        if !mesh
            .positions
            .iter()
            .chain(&mesh.normals)
            .chain(&mesh.texcoords)
            .all(|v| v.is_finite())
        {
            return Err(format!("Coordonnées non finies dans {}", model.name).into());
        }
        let vertices = mesh
            .positions
            .chunks_exact(3)
            .zip(mesh.normals.chunks_exact(3))
            .zip(mesh.texcoords.chunks_exact(2))
            .map(|((position, normal), uv)| {
                let position = to_world(position);
                if let Some(index) = wheel {
                    minimum[index] = minimum[index].min(position);
                    maximum[index] = maximum[index].max(position);
                }
                let normal = to_world(normal).normalize_or_zero();
                Vertex::lit(position, vec2(uv[0], 1.0 - uv[1]), tint, normal)
            })
            .collect::<Vec<_>>();
        if vertices.len() * 3 != mesh.positions.len() {
            return Err("Normales ou coordonnées UV manquantes".into());
        }
        let indices = mesh
            .indices
            .into_iter()
            .map(u16::try_from)
            .collect::<std::result::Result<_, _>>()?;
        let panel_id = resolve_panel_id(&model.name, panels);
        let strut_role = StrutRole::from_model_name(&model.name);
        parts.push(PartGeometry {
            vertices,
            indices,
            texture,
            tint,
            alpha,
            layer: layer_for_name(&model.name),
            control_kind: control_kind_for_name(&model.name),
            panel_id,
            strut_role,
            mount: PartMount {
                wheel,
                pivot: Vec3::ZERO,
                panel: panel_id.map(PanelId::index),
            },
        });
    }
    finalize_car_parts(parts, minimum, maximum, kind)
}

#[cfg(test)]
pub(in crate::drive) fn car_geometry(obj: &[u8], source: &CarMaterials<'_>) -> Result<CarGeometry> {
    car_geometry_for(obj, source, None, None)
}

pub(super) fn rear_fender_lift(position: Vec3, hub: Vec3, radius: f32) -> f32 {
    let smooth = |low, high, value| {
        let t = f32::clamp((value - low) / (high - low), 0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    };
    let outward = (position.x.abs() - hub.x.abs()) / radius;
    let above = (position.y - hub.y) / radius;
    let longitudinal = (position.z - hub.z).abs() / radius;
    // Blend the shoulder of the arch into the quarter panel and the sills.
    smooth(-0.16, 0.10, outward)
        * smooth(0.50, 0.82, above)
        * (1.0 - smooth(1.33, 1.75, above))
        * (1.0 - smooth(0.78, 1.55, longitudinal))
}

pub(in crate::drive) fn car_geometry_for(
    obj: &[u8],
    source: &CarMaterials<'_>,
    package: Option<&Package>,
    wheels: Option<CarParts>,
) -> Result<CarGeometry> {
    let parts = car_parts(
        obj,
        source,
        package.is_none_or(|package| package.vehicle.legacy_axes()),
        CarPartsKind::Complete,
        package.and_then(|package| package.vehicle.panels.as_ref()),
    )?;
    build_car_geometry(parts, source, package, wheels)
}

pub(in crate::drive) fn car_geometry_from_parsed(
    model: &crate::car::ParsedCarModel,
    source: &CarMaterials<'_>,
    package: Option<&Package>,
    wheels: Option<CarParts>,
) -> Result<CarGeometry> {
    let parts = car_parts_from_parsed(
        model,
        CarPartsKind::Complete,
        package.and_then(|package| package.vehicle.panels.as_ref()),
    )?;
    build_car_geometry(parts, source, package, wheels)
}

pub(super) fn extract_mirror_parts(parts: &mut Vec<PartGeometry>) {
    if parts
        .iter()
        .any(|p| matches!(p.panel_id, Some(PanelId::MirrorL | PanelId::MirrorR)))
    {
        return;
    }

    let mut main_half_width = 0.0_f32;
    let mut per_part_components: Vec<(usize, Vec<Vec<usize>>)> = Vec::new();

    for (part_idx, part) in parts.iter().enumerate() {
        if part.mount.wheel.is_some()
            || part.layer != ShellLayer::Exterior
            || part.panel_id.is_some()
            || part.indices.len() < 3
        {
            continue;
        }
        let face_count = part.indices.len() / 3;
        let mut vert_to_faces: HashMap<u16, Vec<usize>> = HashMap::new();
        for f in 0..face_count {
            for k in 0..3 {
                let vi = part.indices[f * 3 + k];
                vert_to_faces.entry(vi).or_default().push(f);
            }
        }
        let mut visited = vec![false; face_count];
        let mut components = Vec::new();
        for seed in 0..face_count {
            if visited[seed] {
                continue;
            }
            visited[seed] = true;
            let mut stack = vec![seed];
            let mut comp = Vec::new();
            while let Some(f) = stack.pop() {
                comp.push(f);
                for k in 0..3 {
                    let vi = part.indices[f * 3 + k];
                    if let Some(nbs) = vert_to_faces.get(&vi) {
                        for &nb in nbs {
                            if !visited[nb] {
                                visited[nb] = true;
                                stack.push(nb);
                            }
                        }
                    }
                }
            }
            if comp.len() >= 20 {
                for &f in &comp {
                    for k in 0..3 {
                        let vi = usize::from(part.indices[f * 3 + k]);
                        main_half_width = main_half_width.max(part.vertices[vi].position.x.abs());
                    }
                }
            }
            components.push(comp);
        }
        per_part_components.push((part_idx, components));
    }

    if main_half_width < 0.5 {
        return;
    }

    let mut new_parts = Vec::new();
    for (part_idx, components) in per_part_components {
        let mut left_faces = Vec::new();
        let mut right_faces = Vec::new();
        let mut remaining_comps = Vec::new();
        let part = &parts[part_idx];
        for comp in components {
            if comp.len() > 24 {
                continue;
            }
            let mut mn = Vec3::splat(f32::INFINITY);
            let mut mx = Vec3::splat(f32::NEG_INFINITY);
            for &f in &comp {
                for k in 0..3 {
                    let p = part.vertices[usize::from(part.indices[f * 3 + k])].position;
                    mn = mn.min(p);
                    mx = mx.max(p);
                }
            }
            let span = mx - mn;
            let center = (mn + mx) * 0.5;
            if span.x > 0.40 || span.y > 0.40 || span.z > 0.40 || center.z <= 0.0 {
                continue;
            }
            if mn.x > main_half_width * 0.65 && mx.x > main_half_width + 0.035 {
                left_faces.extend(comp);
            } else if mx.x < -main_half_width * 0.65 && mn.x < -(main_half_width + 0.035) {
                right_faces.extend(comp);
            } else if comp.len() <= 6 && span.x <= 0.25 && span.y <= 0.25 && span.z <= 0.25 {
                remaining_comps.push((comp, mn, mx));
            }
        }
        // Absorb adjacent tiny stalk-base components touching the extracted mirror box.
        let bounds_of = |faces: &[usize]| -> (Vec3, Vec3) {
            let mut mn = Vec3::splat(f32::INFINITY);
            let mut mx = Vec3::splat(f32::NEG_INFINITY);
            for &f in faces {
                for k in 0..3 {
                    let p = part.vertices[usize::from(part.indices[f * 3 + k])].position;
                    mn = mn.min(p);
                    mx = mx.max(p);
                }
            }
            (mn, mx)
        };
        let (l_min, l_max) = bounds_of(&left_faces);
        let (r_min, r_max) = bounds_of(&right_faces);
        for (comp, mn, mx) in remaining_comps {
            let touches = |b_min: Vec3, b_max: Vec3| -> bool {
                comp.iter().any(|&f| {
                    (0..3).any(|k| {
                        let p = part.vertices[usize::from(part.indices[f * 3 + k])].position;
                        p.clamp(b_min, b_max).distance(p) <= 0.02
                    })
                })
            };
            if !left_faces.is_empty() && mn.x > main_half_width * 0.65 && touches(l_min, l_max) {
                left_faces.extend(comp);
            } else if !right_faces.is_empty()
                && mx.x < -main_half_width * 0.65
                && touches(r_min, r_max)
            {
                right_faces.extend(comp);
            }
        }
        if left_faces.is_empty() && right_faces.is_empty() {
            continue;
        }
        let mut removed = vec![false; part.indices.len() / 3];
        for &f in left_faces.iter().chain(&right_faces) {
            removed[f] = true;
        }
        let build_extracted = |faces: &[usize], pid: PanelId| -> PartGeometry {
            let mut remap: HashMap<u16, u16> = HashMap::new();
            let mut vertices = Vec::new();
            let mut indices = Vec::with_capacity(faces.len() * 3);
            for &f in faces {
                for k in 0..3 {
                    let old = part.indices[f * 3 + k];
                    let new_idx = *remap.entry(old).or_insert_with(|| {
                        let idx = vertices.len() as u16;
                        vertices.push(part.vertices[usize::from(old)]);
                        idx
                    });
                    indices.push(new_idx);
                }
            }
            PartGeometry {
                vertices,
                indices,
                texture: part.texture.clone(),
                tint: part.tint,
                alpha: part.alpha,
                layer: ShellLayer::Exterior,
                control_kind: None,
                panel_id: Some(pid),
                strut_role: None,
                mount: PartMount {
                    wheel: None,
                    pivot: Vec3::ZERO,
                    panel: Some(pid.index()),
                },
            }
        };
        if !left_faces.is_empty() {
            new_parts.push(build_extracted(&left_faces, PanelId::MirrorL));
        }
        if !right_faces.is_empty() {
            new_parts.push(build_extracted(&right_faces, PanelId::MirrorR));
        }
        let mut kept_indices = Vec::with_capacity(part.indices.len());
        for (f, &is_removed) in removed.iter().enumerate() {
            if !is_removed {
                kept_indices.extend_from_slice(&part.indices[f * 3..f * 3 + 3]);
            }
        }
        parts[part_idx].indices = kept_indices;
    }
    parts.extend(new_parts);
}

pub(super) fn reparent_tailgate_inner_glass(parts: &mut Vec<PartGeometry>) {
    let mut t_min = Vec3::splat(f32::INFINITY);
    let mut t_max = Vec3::splat(f32::NEG_INFINITY);
    for part in parts.iter() {
        if part.panel_id == Some(PanelId::Tailgate) {
            for v in &part.vertices {
                t_min = t_min.min(v.position);
                t_max = t_max.max(v.position);
            }
        }
    }
    if !t_min.is_finite() {
        return;
    }
    let max_abs_x = t_max.x.abs().max(t_min.x.abs()) + 0.04;
    let mut new_parts = Vec::new();
    for part in parts.iter_mut() {
        if part.mount.wheel.is_some()
            || part.panel_id.is_some()
            || part.alpha != Alpha::Glass
            || part.indices.len() < 3
        {
            continue;
        }
        let face_count = part.indices.len() / 3;
        let mut moved = Vec::new();
        let mut kept_indices = Vec::with_capacity(part.indices.len());
        for f in 0..face_count {
            let tri = [
                part.indices[f * 3],
                part.indices[f * 3 + 1],
                part.indices[f * 3 + 2],
            ];
            let inside = tri.into_iter().all(|idx| {
                let p = part.vertices[usize::from(idx)].position;
                p.x.abs() <= max_abs_x
                    && p.z >= t_min.z - 0.04
                    && p.z <= t_max.z + 0.04
                    && p.y >= t_min.y - 0.04
                    && p.y <= t_max.y + 0.06
            });
            if inside {
                moved.push(tri);
            } else {
                kept_indices.extend_from_slice(&tri);
            }
        }
        if moved.is_empty() {
            continue;
        }
        let mut remap: HashMap<u16, u16> = HashMap::new();
        let mut vertices = Vec::new();
        let mut indices = Vec::with_capacity(moved.len() * 3);
        for tri in moved {
            for old in tri {
                let new_idx = *remap.entry(old).or_insert_with(|| {
                    let idx = vertices.len() as u16;
                    vertices.push(part.vertices[usize::from(old)]);
                    idx
                });
                indices.push(new_idx);
            }
        }
        part.indices = kept_indices;
        new_parts.push(PartGeometry {
            vertices,
            indices,
            texture: part.texture.clone(),
            tint: part.tint,
            alpha: part.alpha,
            layer: part.layer,
            control_kind: None,
            panel_id: Some(PanelId::Tailgate),
            strut_role: None,
            mount: PartMount {
                wheel: None,
                pivot: Vec3::ZERO,
                panel: Some(PanelId::Tailgate.index()),
            },
        });
    }
    parts.extend(new_parts);
}

pub(super) fn build_car_geometry(
    base: CarParts,
    source: &CarMaterials<'_>,
    package: Option<&Package>,
    alternate_wheels: Option<CarParts>,
) -> Result<CarGeometry> {
    let CarParts {
        meshes: mut parts,
        mut centers,
        mut radii,
        mut widths,
    } = base;
    let (mut axles, exhaust_position) = if let Some(package) = package {
        let vehicle = &package.vehicle;
        if let Some(points) = vehicle.wheel_centers_m {
            let pivots = points.map(Vec3::from_array);
            if pivots
                .iter()
                .zip(centers)
                .zip(radii)
                .any(|((&pivot, center), radius)| {
                    !pivot.is_finite() || pivot.distance(center) > radius * 0.35
                })
            {
                return Err("Pivot trop éloigné du centre du maillage de roue".into());
            }
            for part in &mut parts {
                if let Some(wheel) = part.mount.wheel {
                    if vehicle.legacy_axes() {
                        // Installed meshes use their original stance. When a
                        // profile supplies a measured stance, move rim and
                        // collider with the pivot.
                        let delta = pivots[wheel] - centers[wheel];
                        for vertex in &mut part.vertices {
                            vertex.position += delta;
                        }
                    }
                    part.mount.pivot = pivots[wheel];
                }
            }
            centers = pivots;
        }
        let mut axles = Axles::from_config(centers, radii, vehicle.chassis, &package.suspension)?;
        axles.underbody = vehicle.underbody(&axles);
        axles.tarmac = vehicle.tarmac_suspension;
        (axles, vehicle.exhaust())
    } else {
        #[cfg(not(test))]
        return Err("Dossier SDK véhicule requis".into());
        #[cfg(test)]
        {
            for part in parts
            .iter_mut()
            .filter(|part| part.mount.wheel.is_none() && part.strut_role.is_none())
        {
                for vertex in &mut part.vertices {
                    vertex.position.y += crate::drive::BODY_VERTICAL_OFFSET;
                }
            }
            let tip = parts
                .iter()
                .find(|part| part.alpha == Alpha::Mask && !part.vertices.is_empty())
                .ok_or("Embout d’échappement absent du maillage 206")?;
            let exhaust = tip
                .vertices
                .iter()
                .map(|vertex| vertex.position)
                .sum::<Vec3>()
                / tip.vertices.len() as f32;
            (Axles::new(centers, radii), Some(exhaust))
        }
    };
    if let Some(wheels) = alternate_wheels {
        // The original pivots and tire radius define the chassis. Use the
        // alternate mesh's own center and radius to fit it to that chassis.
        parts.retain(|part| part.mount.wheel.is_none());
        parts.extend(
            wheels
                .meshes
                .into_iter()
                .filter(|part| part.mount.wheel.is_some()),
        );
        radii = wheels.radii;
        widths = wheels.widths;
    }
    axles.wheel_widths = widths;
    extract_mirror_parts(&mut parts);
    reparent_tailgate_inner_glass(&mut parts);
    let body_offset = package.map_or(0.0, |package| package.vehicle.body_offset_m);
    for part in &mut parts {
        if let Some(index) = part.mount.wheel {
            let center = part.mount.pivot;
            let scale = axles.wheels[index].static_radius() / radii[index];
            let scale = vec3(1.0, scale, scale);
            let inv_scale = vec3(1.0, 1.0 / scale.y, 1.0 / scale.z);
            for vertex in &mut part.vertices {
                vertex.position = centers[index] + (vertex.position - center) * scale;
                vertex.normal = (vertex.normal * inv_scale).normalize_or_zero();
            }
            part.mount.pivot = centers[index];
        } else if part.strut_role.is_none() {
            for vertex in &mut part.vertices {
                vertex.position.y += body_offset;
            }
        }
    }
    let mut collision_parts = Vec::with_capacity(parts.len());
    for part in &parts {
        if part.mount.wheel.is_none() && part.layer != ShellLayer::Exterior {
            continue;
        }
        let mask = if part.alpha == Alpha::Mask {
            let bytes = source
                .textures
                .get(&part.texture)
                .ok_or("Texture de collision absente")?;
            Some(TextureMask::load(bytes)?)
        } else {
            None
        };
        let mut faces = Vec::with_capacity(part.indices.len() / 3);
        for face in part.indices.chunks_exact(3) {
            let triangle = std::array::from_fn(|i| {
                let vertex = &part.vertices[usize::from(face[i])];
                TexturedVertex {
                    position: vertex.position,
                    uv: vertex.uv,
                }
            });
            if let Some(mask) = &mask {
                mask.clip(triangle, |triangle| faces.push(triangle));
            } else {
                faces.push(triangle.map(|vertex| vertex.position));
            }
        }
        collision_parts.push((part.mount, faces));
    }
    if let Some(package) = package {
        let lift = package.vehicle.body_visual_offset_m;
        let fender_lift = package.vehicle.rear_fender_visual_lift_m;
        let rear_radius = axles.wheels[2].static_radius();
        for part in parts
            .iter_mut()
            .filter(|part| part.mount.wheel.is_none() && part.strut_role.is_none())
        {
            let apply_fender = part.layer == ShellLayer::Exterior && fender_lift > 0.0;
            for vertex in &mut part.vertices {
                let arch_weight = if apply_fender {
                    let hub = centers[if vertex.position.x >= 0.0 { 2 } else { 3 }];
                    rear_fender_lift(vertex.position - Vec3::Y * body_offset, hub, rear_radius)
                } else {
                    0.0
                };
                vertex.position.y += lift + arch_weight * fender_lift;
            }
        }
    }
    let architecture = if let Some(package) = package {
        let mid_axle_z = 0.5 * (axles.axle_z[0] + axles.axle_z[1]);
        VehicleArchitecture::from_layout_and_cg(
            package.vehicle.drive_layout(),
            axles.center_of_mass.z,
            mid_axle_z,
        )
    } else {
        VehicleArchitecture::FrontEngineAwd
    };
    Ok(CarGeometry {
        axles,
        architecture,
        collider: CarCollider::new(collision_parts),
        damage: package.and_then(|package| package.vehicle.damage.clone()),
        panels: package.and_then(|package| package.vehicle.panels.clone()),
        exhaust_position,
        installed_exhaust: package.and_then(|package| package.vehicle.installed_exhaust.clone()),
        cin_stem: package.and_then(|package| package.vehicle.cin_stem()),
        parts,
    })
}

pub(super) fn sync_parts_with_shell(parts: &mut [Part], shell: &ShellDeformation) {
    for part in parts.iter_mut() {
        if part.mount.wheel.is_some() || part.strut_role.is_some() {
            continue;
        }
        for (((local, mesh_v), &rest), &node) in part
            .local
            .iter_mut()
            .zip(&mut part.mesh.vertices)
            .zip(&part.rest_positions)
            .zip(&part.shell_nodes)
        {
            let pos = rest + shell.offset(node);
            local.position = pos;
            mesh_v.position = pos;
        }
    }
    let mut normals = vec![Vec3::ZERO; shell.node_count()];
    for part in parts.iter() {
        if part.mount.wheel.is_some()
            || part.strut_role.is_some()
            || part.alpha == Alpha::Glass
            || part.layer == ShellLayer::Interior
        {
            continue;
        }
        for tri in part
            .mesh
            .indices
            .chunks_exact(3)
            .chain(part.opaque_frame_indices.chunks_exact(3))
        {
            let [i0, i1, i2] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
            let a = part.local[i0].position;
            let b = part.local[i1].position;
            let c = part.local[i2].position;
            let n = (b - a).cross(c - a);
            if n.length_squared() > 1e-12 {
                normals[part.shell_nodes[i0]] += n;
                normals[part.shell_nodes[i1]] += n;
                normals[part.shell_nodes[i2]] += n;
            }
        }
    }
    for part in parts.iter_mut() {
        if part.mount.wheel.is_some() || part.strut_role.is_some() {
            continue;
        }
        let allow_deform_normal =
            part.alpha != Alpha::Glass && part.layer != ShellLayer::Interior;
        for ((((local, mesh_v), &rest_n), &node), _) in part
            .local
            .iter_mut()
            .zip(&mut part.mesh.vertices)
            .zip(&part.rest_normals)
            .zip(&part.shell_nodes)
            .zip(0usize..)
        {
            let dent = shell.dent_ratio(node);
            let crease = 1.0 - 0.26 * dent;
            let rgba = Color::new(
                part.tint.r * crease,
                part.tint.g * crease,
                part.tint.b * crease,
                part.tint.a,
            )
            .to_u8_array();
            local.color = rgba;
            mesh_v.color = rgba;
            let final_n = if allow_deform_normal && dent > 0.0 {
                let deformed_n = normals[node].normalize_or_zero();
                if deformed_n.length_squared() > 1e-6 {
                    let blended = rest_n
                        .lerp(deformed_n, (dent * 2.0).clamp(0.0, 1.0))
                        .normalize_or_zero();
                    if blended.length_squared() > 1e-6 {
                        blended
                    } else {
                        rest_n
                    }
                } else {
                    rest_n
                }
            } else {
                rest_n
            };
            local.normal = final_n;
            mesh_v.normal = final_n;
        }
    }
}

pub(super) fn draw_part_with_model(part: &Part, indices: Option<&[u16]>, model: Mat4) {
    draw_part_with_prev_model(part, indices, model, model);
}

pub(super) fn draw_part_with_prev_model(
    part: &Part,
    indices: Option<&[u16]>,
    model: Mat4,
    prev_model: Mat4,
) {
    if let Some(indices) = indices {
        draw_mesh_indexed_with_prev_model(&part.mesh, indices, model, prev_model);
    } else if let Some(static_mesh) = &part.static_mesh {
        draw_static_mesh_with_prev_model(static_mesh, model, prev_model);
    } else {
        draw_mesh_with_prev_model(&part.mesh, model, prev_model);
    }
}

pub(super) fn draw_scene_car_parts(
    parts: &[Part],
    models: &[Option<Mat4>],
    prev_models: &[Option<Mat4>],
    solid: &Material,
    transparent: &Material,
) {
    let prev_for = |idx: usize, fallback: Mat4| prev_models.get(idx).and_then(|m| *m).unwrap_or(fallback);
    // Group opaque non-RT and RT-reflective car parts so RT draws form one contiguous span.
    gl_use_material(solid);
    solid.set_alpha_mode(Alpha::Opaque);
    for (idx, (part, model)) in parts.iter().zip(models).enumerate() {
        if part.alpha == Alpha::Opaque
            && part_spec_strength(part) < 0.15
            && let Some(model) = *model
        {
            solid.set_spec_strength(part_spec_strength(part));
            draw_part_with_prev_model(part, None, model, prev_for(idx, model));
        }
    }
    for (idx, (part, model)) in parts.iter().zip(models).enumerate() {
        if part.alpha == Alpha::Opaque
            && part_spec_strength(part) >= 0.15
            && let Some(model) = *model
        {
            solid.set_spec_strength(part_spec_strength(part));
            draw_part_with_prev_model(part, None, model, prev_for(idx, model));
        }
    }
    solid.set_alpha_mode(Alpha::Mask);
    for (idx, (part, model)) in parts.iter().zip(models).enumerate() {
        if part.alpha == Alpha::Mask
            && let Some(model) = *model
        {
            solid.set_spec_strength(part_spec_strength(part));
            draw_part_with_prev_model(part, None, model, prev_for(idx, model));
        }
    }
    gl_use_material(solid);
    solid.set_alpha_mode(Alpha::BrokenGlass);
    for (idx, (part, model)) in parts.iter().zip(models).enumerate() {
        if !part.opaque_frame_indices.is_empty()
            && let Some(model) = *model
        {
            solid.set_spec_strength(0.08_f32);
            draw_part_with_prev_model(
                part,
                Some(&part.opaque_frame_indices),
                model,
                prev_for(idx, model),
            );
        }
    }
    solid.set_spec_strength(0.0_f32);
    gl_use_material(transparent);
    transparent.set_alpha_mode(Alpha::Glass);
    for (idx, (part, model)) in parts.iter().zip(models).enumerate() {
        if part.alpha == Alpha::Glass
            && !part.mesh.indices.is_empty()
            && let Some(model) = *model
        {
            transparent.set_spec_strength(part_spec_strength(part));
            draw_part_with_prev_model(part, None, model, prev_for(idx, model));
        }
    }
    transparent.set_spec_strength(0.0_f32);
    gl_use_default_material();
}

pub(super) fn glass_triangle_zone(center: Vec3, normal: Vec3, panel_id: Option<PanelId>) -> usize {
    if panel_id == Some(PanelId::Tailgate) {
        return 3;
    }
    if normal.x.abs() > normal.z.abs() * 1.2 {
        usize::from(center.x < 0.0)
    } else {
        2 + usize::from(center.z < 0.0)
    }
}

pub(super) fn apply_broken_windows(
    parts: &mut [Part],
    glass_faces: &[(usize, Vec<([u16; 3], Option<usize>)>)],
    broken: [bool; 4],
) {
    for (index, faces) in glass_faces {
        let part = &mut parts[*index];
        part.mesh.indices.clear();
        part.opaque_frame_indices.clear();
        for (triangle, zone) in faces {
            match zone {
                Some(z) if !broken[*z] => part.mesh.indices.extend(triangle),
                _ => part.opaque_frame_indices.extend(triangle),
            }
        }
    }
}

pub(super) fn draw_car_parts<'a>(
    parts: impl Iterator<Item = &'a Part> + Clone,
    solid: &Material,
    transparent: &Material,
) {
    for alpha in [Alpha::Opaque, Alpha::Mask, Alpha::Glass] {
        let material = if alpha == Alpha::Glass {
            transparent
        } else {
            solid
        };
        gl_use_material(material);
        material.set_alpha_mode(alpha);
        for part in parts.clone().filter(|part| part.alpha == alpha) {
            draw_mesh(&part.mesh);
        }
    }
    gl_use_default_material();
}

pub(super) fn body_rain_points(parts: &[Part]) -> Vec<Vec3> {
    let samples = [-0.40, -0.13, 0.13, 0.40]
        .into_iter()
        .flat_map(|x| [-0.65, -0.27, 0.12, 0.45, 0.85].map(|z| vec2(x, z)));
    samples
        .filter_map(|point| {
            let mut height: Option<f32> = None;
            for part in parts.iter().filter(|p| p.mount.wheel.is_none()) {
                for tri in part.mesh.indices.chunks_exact(3) {
                    let [a, b, c] =
                        [tri[0], tri[1], tri[2]].map(|i| part.local[usize::from(i)].position);
                    let ab = (b - a).xz();
                    let ac = (c - a).xz();
                    let area = ab.perp_dot(ac);
                    if area.abs() < 0.00001 {
                        continue;
                    }
                    let offset = point - a.xz();
                    let u = offset.perp_dot(ac) / area;
                    let v = ab.perp_dot(offset) / area;
                    if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                        let y = a.y + (b.y - a.y) * u + (c.y - a.y) * v;
                        height = Some(height.map_or(y, |top| top.max(y)));
                    }
                }
            }
            height.map(|height| vec3(point.x, height + 0.035, point.y))
        })
        .collect()
}

pub(super) fn compute_gopro_mounts(parts: &[Part]) -> (Vec3, Vec3) {
    let mut triangles = Vec::new();
    for part in parts.iter().filter(|p| {
        p.mount.wheel.is_none() && p.alpha != Alpha::Glass && p.layer == ShellLayer::Exterior
    }) {
        for tri in part.mesh.indices.chunks_exact(3) {
            triangles.push([
                part.local[usize::from(tri[0])].position,
                part.local[usize::from(tri[1])].position,
                part.local[usize::from(tri[2])].position,
            ]);
        }
    }
    compute_gopro_mounts_from_triangles(&triangles)
}

pub(super) fn compute_gopro_mounts_from_triangles(triangles: &[[Vec3; 3]]) -> (Vec3, Vec3) {
    let mut max_z = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    for tri in triangles {
        for &p in tri {
            max_z = max_z.max(p.z);
            min_y = min_y.min(p.y);
        }
    }
    if !max_z.is_finite() || !min_y.is_finite() {
        return (vec3(0.0, 0.43, 0.88), vec3(0.0, -0.10, 2.04));
    }

    let z_hood = max_z * 0.44;
    let mut hood_surface_y: Option<f32> = None;
    for x in [0.0_f32, -0.15, 0.15] {
        let point = vec2(x, z_hood);
        for &[a, b, c] in triangles {
            let ab = (b - a).xz();
            let ac = (c - a).xz();
            let area = ab.perp_dot(ac);
            if area.abs() < 1e-5 {
                continue;
            }
            let offset = point - a.xz();
            let u = offset.perp_dot(ac) / area;
            let v = ab.perp_dot(offset) / area;
            if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                let y = a.y + (b.y - a.y) * u + (c.y - a.y) * v;
                hood_surface_y = Some(hood_surface_y.map_or(y, |top| top.max(y)));
            }
        }
        if hood_surface_y.is_some() {
            break;
        }
    }
    let hood_y = hood_surface_y.unwrap_or_else(|| {
        let mut best_y = 0.29_f32;
        let mut best_dist = f32::INFINITY;
        for tri in triangles {
            for &p in tri {
                if p.x.abs() <= 0.30 {
                    let d = (p.z - z_hood).abs();
                    if d < best_dist {
                        best_dist = d;
                        best_y = p.y;
                    }
                }
            }
        }
        best_y
    });
    let hood_eye = vec3(0.0, hood_y + 0.14, z_hood);

    let mut nose_min_y = f32::INFINITY;
    let mut nose_max_y = f32::NEG_INFINITY;
    for tri in triangles {
        for &p in tri {
            if p.z >= max_z - 0.15 && p.x.abs() <= 0.40 {
                nose_min_y = nose_min_y.min(p.y);
                nose_max_y = nose_max_y.max(p.y);
            }
        }
    }
    let bumper_y = if nose_min_y.is_finite() && nose_max_y.is_finite() {
        (nose_min_y + (nose_max_y - nose_min_y) * 0.45).max(min_y + 0.10)
    } else {
        min_y + 0.25
    };
    let bumper_eye = vec3(0.0, bumper_y, max_z + 0.04);
    (hood_eye, bumper_eye)
}

/// Extracts the exact 1:1 rear-facing mirror glass triangles (`n.z < -0.72`) from a wing mirror
/// panel (`MirrorL` / `MirrorR`) while keeping the housing mesh intact so its painted/black bezel
/// stays preserved, and builds a pixel-accurate alpha mask from the fake mirror drawn in the texture.
pub(super) fn extract_mirror_glass_geometry(
    parts: &mut [Part],
    target_id: PanelId,
    texture_images: &HashMap<String, Image>,
) -> Option<crate::drive::mirrors::MirrorGlassGeometry> {
    let mut positions = Vec::new();
    let mut indices = Vec::new();
    let mut raw_uvs = Vec::new();
    let mut source_texture_name: Option<String> = None;
    let mut mn = Vec3::splat(f32::INFINITY);
    let mut mx = Vec3::splat(f32::NEG_INFINITY);

    for part in parts.iter_mut().filter(|p| p.panel_id == Some(target_id)) {
        for &p in &part.rest_positions {
            mn = mn.min(p);
            mx = mx.max(p);
        }
        for tri in part.mesh.indices.chunks_exact(3) {
            let [a, b, c] = [
                part.rest_positions[usize::from(tri[0])],
                part.rest_positions[usize::from(tri[1])],
                part.rest_positions[usize::from(tri[2])],
            ];
            let n = (b - a).cross(c - a).normalize_or_zero();
            if n.z < -0.72 {
                let offset = n * 0.0012;
                let base = positions.len() as u16;
                positions.extend_from_slice(&[a + offset, b + offset, c + offset]);
                indices.extend_from_slice(&[base, base + 1, base + 2]);
                raw_uvs.extend_from_slice(&[
                    part.local[usize::from(tri[0])].uv,
                    part.local[usize::from(tri[1])].uv,
                    part.local[usize::from(tri[2])].uv,
                ]);
                if source_texture_name.is_none() && !part.texture_name.is_empty() {
                    source_texture_name = Some(part.texture_name.clone());
                }
            }
        }
    }

    if !indices.is_empty() {
        let (mask_texture, mask_uvs) = source_texture_name
            .as_deref()
            .and_then(|name| texture_images.get(name))
            .and_then(|img| crate::drive::mirrors::build_mirror_mask_image(img, &raw_uvs))
            .map_or((None, Vec::new()), |(mask_img, uvs)| {
                let tex = Texture2D::from_image(&mask_img);
                tex.set_filter(FilterMode::Linear);
                (Some(tex), uvs)
            });
        return Some(crate::drive::mirrors::MirrorGlassGeometry {
            positions,
            indices,
            mask_uvs,
            mask_texture,
        });
    }
    if mn.is_finite() && mx.is_finite() {
        // Fallback: rear face of mirror housing bounding box.
        let z = mn.z - 0.002;
        return Some(crate::drive::mirrors::MirrorGlassGeometry {
            positions: vec![
                vec3(mn.x, mn.y, z),
                vec3(mx.x, mn.y, z),
                vec3(mx.x, mx.y, z),
                vec3(mn.x, mx.y, z),
            ],
            indices: vec![0, 1, 2, 0, 2, 3],
            mask_uvs: Vec::new(),
            mask_texture: None,
        });
    }
    None
}

#[cfg(test)]
mod direct_c3d_tests {
    use super::*;

    #[test]
    fn direct_c3d_car_parts_matches_obj_roundtrip() -> Result<()> {
        // Synthetic 4-wheel (AVG, AVD, ARG, ARD) + body C3D model in C3D coordinates:
        // Rust car space (+X left, +Y up, +Z forward) = (C3D z, C3D y, C3D x).
        let wheel_verts = [
            ([-0.3, -0.3, -0.1], [0.0, 1.0, 0.0], [0.0, 0.0]),
            ([0.3, -0.3, 0.1], [0.0, 1.0, 0.0], [1.0, 0.0]),
            ([0.0, 0.3, 0.1], [0.0, 1.0, 0.0], [0.5, 1.0]),
        ];
        let body_verts = [
            ([-1.5, 0.2, -0.8], [0.0, 1.0, 0.0], [0.1, 0.2]),
            ([1.5, 0.2, 0.8], [0.0, 1.0, 0.0], [0.9, 0.2]),
            ([0.0, 1.2, 0.0], [0.0, 1.0, 0.0], [0.5, 0.8]),
        ];
        let tris = [([0, 1, 2], 0)];
        let nodes = [
            (None, Some(1), [0.0, 0.0, 0.0]),        // body
            (Some(0), Some(0), [1.2, 0.3, 0.75]),    // roue_1 AVG (+X left, +Z front)
            (Some(0), Some(0), [1.2, 0.3, -0.75]),   // roue_2 AVD (-X right, +Z front)
            (Some(0), Some(0), [-1.2, 0.3, 0.75]),   // roue_3 ARG (+X left, -Z rear)
            (Some(0), Some(0), [-1.2, 0.3, -0.75]),  // roue_4 ARD (-X right, -Z rear)
        ];
        let buf = crate::car::build_synthetic_c3d(
            &nodes,
            &[(&wheel_verts, &tris), (&body_verts, &tris)],
            &["ap2dbodf"],
        );
        let parsed = crate::car::parse_car_model(&buf, [1, 2, 3, 4], &[], false, None)?;
        let direct = car_parts_from_parsed(&parsed, CarPartsKind::Complete, None)?;

        let exported =
            crate::car::export_model(&buf, "test.mtl", [1, 2, 3, 4], &[], false, None)?;
        let materials = CarMaterials {
            mtl: b"newmtl ap2dbodf\nKd 1 1 1\nmap_Kd ap2dbodf.dds\n".to_vec(),
            textures: Default::default(),
        };
        let via_obj = car_parts(&exported.obj, &materials, true, CarPartsKind::Complete, None)?;

        assert_eq!(direct.meshes.len(), via_obj.meshes.len());
        for i in 0..4 {
            assert!(direct.centers[i].abs_diff_eq(via_obj.centers[i], 1e-5));
            assert!((direct.radii[i] - via_obj.radii[i]).abs() < 1e-5);
            assert!((direct.widths[i] - via_obj.widths[i]).abs() < 1e-5);
        }
        for (a, b) in direct.meshes.iter().zip(&via_obj.meshes) {
            assert_eq!(a.texture, b.texture);
            assert_eq!(a.indices, b.indices);
            assert_eq!(a.vertices.len(), b.vertices.len());
            for (va, vb) in a.vertices.iter().zip(&b.vertices) {
                assert!(va.position.abs_diff_eq(vb.position, 1e-5));
                assert!(va.normal.abs_diff_eq(vb.normal, 1e-5));
                assert!(va.uv.abs_diff_eq(vb.uv, 1e-5));
            }
        }
        Ok(())
    }

    #[test]
    fn alpha_for_material_detects_generic_pc_glass_suffixes() {
        assert_eq!(alpha_for_material(Some("afoglidf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("afoglodf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("affglidf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("affglodf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("afpgladf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("afpglidf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("ap2glidf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("asiglodf")), Alpha::Glass);
        assert_eq!(alpha_for_material(Some("sdk_glass")), Alpha::Glass);
        assert_eq!(
            alpha_for_material(Some(crate::car::EXHAUST_MATERIAL)),
            Alpha::Mask
        );
        assert_eq!(alpha_for_material(Some("afodbodf")), Alpha::Opaque);
        assert_eq!(alpha_for_material(None), Alpha::Opaque);
    }
}
