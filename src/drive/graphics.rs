use std::{collections::HashMap, io::Cursor, path::Path};

use image_dds::{ddsfile::Dds, image_from_dds};
use macroquad::{
    miniquad::{
        BlendFactor, BlendState, BlendValue, Comparison, CullFace, Equation, MipmapFilterMode,
        PipelineParams, TextureWrap, UniformDesc, UniformType,
    },
    models::{Mesh, Vertex},
    prelude::*,
};

use crate::{CarMaterials, Result, archive, car, car_materials, decode, u16_at, u32_at};

use super::{
    STEP,
    effects::{Effects, EffectsRenderer, window_zone},
    exhaust::EXHAUST_TICK,
    obstacles::{BillboardBasis, CarCollider, PartMount},
    physics::Car,
    props::{Prop, PropTransform},
    stage_model::{GroundMaterial, SceneryMaterial, StageModel},
    suspension::Axles,
    terrain::Terrain,
    texture_mask::{TextureMask, TexturedVertex},
    track_to_world,
    vehicle::Package,
};

const TERRAIN_BATCH: usize = 3_000;
const SCENERY_DISTANCE: f32 = 260.0;
const MODELS_206: [(&str, CarPartsKind); 3] = [
    ("206a1N.c3d", CarPartsKind::Complete),
    ("206a1L.c3d", CarPartsKind::WheelsOnly),
    ("206a1S.c3d", CarPartsKind::WheelsOnly),
];

fn wheel_variant_206(tires: super::Tires) -> usize {
    use super::Tires;
    match tires {
        Tires::DryTarmac | Tires::WetTarmac => 1,
        Tires::Snow => 2,
        _ => 0,
    }
}

const VERTEX_SHADER: &str = r#"#version 100
attribute vec3 position;
attribute vec2 texcoord;
attribute vec4 color0;
attribute vec4 normal;
uniform mat4 Model;
uniform mat4 Projection;
uniform vec3 billboard_right;
uniform vec3 billboard_forward;
varying vec2 uv;
varying lowp vec4 tint;
varying float distance_to_camera;
void main() {
    // Macroquad exposes a spare vertex attribute. Scenery billboards store
    // local offsets there, with zero offsets on all other geometry.
    vec3 offset = billboard_right * normal.x + vec3(0.0, normal.y, 0.0)
                  + billboard_forward * normal.z;
    gl_Position = Projection * Model * vec4(position + offset, 1.0);
    uv = texcoord;
    tint = color0 / 255.0;
    distance_to_camera = gl_Position.w;
}"#;

const FRAGMENT_SHADER: &str = r#"#version 100
precision mediump float;
uniform sampler2D Texture;
uniform float alpha_mode;
uniform float terrain_wetness;
varying vec2 uv;
varying lowp vec4 tint;
varying float distance_to_camera;
void main() {
    vec4 texel = texture2D(Texture, uv);
    if (alpha_mode > 2.5) {
        // Flame and halo DDS files encode light in RGB over opaque black.
        float strength = max(texel.r, max(texel.g, texel.b)) * texel.a * tint.a;
        if (strength < 0.004) discard;
        gl_FragColor = vec4(texel.rgb * tint.rgb, texel.a * tint.a);
        return;
    }
    if (alpha_mode > 0.5 && texel.a < 0.5 && alpha_mode < 1.5) discard;
    if (alpha_mode > 1.5 && texel.a * tint.a < 0.004) discard;
    vec3 fog_color = vec3(0.68, 0.75, 0.77);
    float fog = smoothstep(50.0, 245.0, distance_to_camera);
    vec3 color = mix(texel.rgb * tint.rgb * (1.0 - terrain_wetness * 0.24), fog_color, fog);
    gl_FragColor = vec4(color, alpha_mode > 1.5 ? texel.a * tint.a : 1.0);
}"#;

pub(super) struct Scene {
    pub axles: Axles,
    pub collider: CarCollider,
    pub exhaust_pan: f32,
    pub rain_surfaces: Vec<Vec3>,
    #[cfg(feature = "acoustics")]
    pub exhaust_position: Option<Vec3>,
    terrain: Vec<Mesh>,
    scenery: Vec<SceneryBatch>,
    prop_transforms: Vec<Option<PropTransform>>,
    car: Vec<Part>,
    shadow: Mesh,
    solid: Material,
    scenery_front_faces: Material,
    transparent: Material,
    exhaust: Option<ExhaustVisuals>,
    effects: EffectsRenderer,
    glass_faces: Vec<(usize, Vec<([u16; 3], usize)>)>,
    broken_windows: [bool; 4],
}

struct SceneryBatch {
    mesh: Mesh,
    prop_vertices: Vec<PropVertex>,
    min: Vec2,
    max: Vec2,
    double_sided: bool,
}

struct PropVertex {
    index: usize,
    prop: usize,
    original: Vertex,
    pole_stump: bool,
}

impl SceneryBatch {
    fn update_props(&mut self, props: &[Option<PropTransform>], eye: Vec2) -> bool {
        let (mut min, mut max) = (self.min, self.max);
        for PropVertex {
            index,
            prop,
            original,
            pole_stump,
        } in &self.prop_vertices
        {
            let vertex = &mut self.mesh.vertices[*index];
            if let Some(transform) = props[*prop].filter(|p| !(*pole_stump && p.detached)) {
                let offset = original.normal.truncate();
                vertex.position = transform.position
                    + transform.axes * (original.position + offset - transform.origin);
                // These vertices are already in world space.
                vertex.normal = Vec4::ZERO;
                min = min.min(vertex.position.xz());
                max = max.max(vertex.position.xz());
            } else {
                vertex.position = original.position;
                vertex.normal = original.normal;
            }
        }
        eye.distance_squared(eye.clamp(min, max)) < SCENERY_DISTANCE.powi(2)
    }
}

pub(super) struct CarGeometry {
    pub axles: Axles,
    pub(super) collider: CarCollider,
    exhaust_position: Option<Vec3>,
    parts: Vec<PartGeometry>,
}

struct PartGeometry {
    vertices: Vec<Vertex>,
    indices: Vec<u16>,
    texture: String,
    alpha: Alpha,
    mount: PartMount,
}

struct CarParts {
    meshes: Vec<PartGeometry>,
    centers: [Vec3; 4],
    radii: [f32; 4],
}

#[derive(Clone, Copy)]
enum CarPartsKind {
    Complete,
    WheelsOnly,
}

struct Part {
    local: Vec<Vertex>,
    mesh: Mesh,
    alpha: Alpha,
    mount: PartMount,
}

impl Part {
    fn load(part: PartGeometry, textures: &HashMap<String, Texture2D>) -> Result<Self> {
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
        Ok(Self {
            mesh: Mesh {
                vertices: part.vertices.clone(),
                indices: part.indices,
                texture,
            },
            local: part.vertices,
            alpha: part.alpha,
            mount: part.mount,
        })
    }
}

pub(crate) struct SetupCar {
    body: Vec<Part>,
    wheels: [Vec<Part>; 3],
    solid: Material,
    transparent: Material,
    sdk: bool,
    pub default_setup: super::CarSetup,
    pub adjustable_power_split: bool,
    pub sdk_description: Option<(String, f32, usize)>,
}

impl SetupCar {
    pub fn load(game: &Path, id: Option<&str>) -> Result<Self> {
        if let Some(id) = id {
            let package = Package::load(game, id)?;
            let (geometry, source) = package.model()?;
            let textures = source
                .textures
                .into_iter()
                .map(|(name, bytes)| Ok((name, car_texture(bytes)?)))
                .collect::<Result<HashMap<_, _>>>()?;
            let mut body = Vec::new();
            let mut wheels: [Vec<Part>; 3] = Default::default();
            for geometry in geometry.parts {
                let part = Part::load(geometry, &textures)?;
                if part.mount.wheel.is_some() {
                    wheels[0].push(part);
                } else {
                    body.push(part);
                }
            }
            return Ok(Self {
                body,
                wheels,
                solid: material(false, CullFace::Nothing)?,
                transparent: material(true, CullFace::Nothing)?,
                sdk: true,
                default_setup: super::CarSetup::with_tires(package.vehicle.tires),
                adjustable_power_split: package.vehicle.adjustable_power_split(),
                sdk_description: Some((
                    package.vehicle.name.clone(),
                    package.vehicle.chassis.mass_kg,
                    package.vehicle.driven_axle_index(),
                )),
            });
        }
        let archive = decode(&game.join("Game/Cars/206a1.bfl"))?;
        let mut textures = HashMap::new();
        let mut body = Vec::new();
        let mut wheels: [Vec<Part>; 3] = Default::default();
        for (variant, (name, kind)) in MODELS_206.into_iter().enumerate() {
            let (parts, materials) = preview_parts_206(game, &archive, name, kind)?;
            for (name, bytes) in materials.textures {
                if let std::collections::hash_map::Entry::Vacant(slot) = textures.entry(name) {
                    slot.insert(dds_texture(bytes)?);
                }
            }
            for geometry in parts.meshes {
                let part = Part::load(geometry, &textures)?;
                if part.mount.wheel.is_some() {
                    wheels[variant].push(part);
                } else if variant == 0 {
                    body.push(part);
                }
            }
        }
        Ok(Self {
            body,
            wheels,
            solid: material(false, CullFace::Nothing)?,
            transparent: material(true, CullFace::Nothing)?,
            sdk: false,
            default_setup: super::CarSetup::default(),
            adjustable_power_split: true,
            sdk_description: None,
        })
    }

    pub fn draw(&mut self, camera: &Camera3D, rotation: Quat, tires: super::Tires, height: f32) {
        let wheels = if self.sdk {
            0
        } else {
            wheel_variant_206(tires)
        };
        set_camera(camera);
        let parts = self.body.iter_mut().chain(&mut self.wheels[wheels]);
        for part in parts {
            let offset = Vec3::Y
                * if part.mount.wheel.is_some() {
                    0.0
                } else {
                    height
                        + if !self.sdk {
                            super::BODY_VERTICAL_OFFSET
                        } else {
                            0.0
                        }
                };
            for (vertex, local) in part.mesh.vertices.iter_mut().zip(&part.local) {
                vertex.position = rotation * (local.position + offset);
            }
        }
        draw_car_parts(
            self.body.iter().chain(&self.wheels[wheels]),
            &self.solid,
            &self.transparent,
        );
        set_default_camera();
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Alpha {
    Opaque = 0,
    Mask = 1,
    Glass = 2,
    Emissive = 3,
}

fn shaded(normal: Vec3, color: Color) -> Color {
    let light = vec3(-0.38, 0.84, 0.36);
    let intensity = 0.69 + 0.31 * normal.dot(light).max(0.0);
    Color::new(
        color.r * intensity,
        color.g * intensity,
        color.b * intensity,
        1.0,
    )
}

fn dds_texture(bytes: &[u8]) -> Result<Texture2D> {
    let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
    Ok(Texture2D::from_rgba8(
        image.width().try_into()?,
        image.height().try_into()?,
        image.as_raw(),
    ))
}

fn car_texture(bytes: &[u8]) -> Result<Texture2D> {
    if bytes.starts_with(b"DDS ") {
        dds_texture(bytes)
    } else {
        Ok(Texture2D::from_image(&Image::from_file_with_format(
            bytes, None,
        )?))
    }
}

pub(super) fn validate_car_texture(bytes: &[u8]) -> Result<()> {
    if bytes.starts_with(b"DDS ") {
        let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
        u16::try_from(image.width())?;
        u16::try_from(image.height())?;
    } else {
        Image::from_file_with_format(bytes, None)?;
    }
    Ok(())
}

fn stage_texture(bytes: &[u8], repeat: bool) -> Result<Texture2D> {
    let texture = car_texture(bytes)?;
    let id = texture.raw_miniquad_id();
    // Texture creation and sampler configuration run on Macroquad's render thread.
    let backend = unsafe { get_internal_gl() }.quad_context;
    if repeat {
        backend.texture_set_wrap(id, TextureWrap::Repeat, TextureWrap::Repeat);
    }
    backend.texture_generate_mipmaps(id);
    backend.texture_set_filter(id, FilterMode::Linear, MipmapFilterMode::Linear);
    Ok(texture)
}

fn stage_meshes(ground: Vec<GroundMaterial>) -> Result<Vec<Mesh>> {
    let mut meshes = Vec::new();
    for material in ground
        .into_iter()
        .filter(|material| !material.vertices.is_empty())
    {
        let texture = stage_texture(&material.texture, material.repeat)?;
        for chunk in material.vertices.chunks(TERRAIN_BATCH * 3) {
            let vertices: Vec<_> = chunk
                .iter()
                .map(|vertex| {
                    let color = shaded(vertex.normal.normalize_or_zero(), WHITE);
                    Vertex::new2(vertex.position, vertex.uv, color)
                })
                .collect();
            meshes.push(Mesh {
                indices: (0..vertices.len() as u16).collect(),
                vertices,
                texture: Some(texture.clone()),
            });
        }
    }
    Ok(meshes)
}

fn scenery_meshes(materials: Vec<SceneryMaterial>) -> Result<Vec<SceneryBatch>> {
    let mut meshes = Vec::new();
    for material in materials
        .into_iter()
        .filter(|material| !material.cells.is_empty())
    {
        let texture = stage_texture(&material.texture, false)?;
        for ((_, _, double_sided), cell) in material.cells {
            for chunk in cell.chunks(TERRAIN_BATCH * 3) {
                let mut min = Vec2::splat(f32::INFINITY);
                let mut max = Vec2::splat(f32::NEG_INFINITY);
                let mut prop_vertices = Vec::new();
                let vertices: Vec<_> = chunk
                    .iter()
                    .enumerate()
                    .map(|(index, scenery)| {
                        let source = scenery.vertex;
                        let offset = scenery.billboard_offset.unwrap_or_default();
                        let radius = Vec2::splat(offset.xz().length());
                        min = min.min(source.position.xz() - radius);
                        max = max.max(source.position.xz() + radius);
                        let normal = scenery.billboard_offset.map_or(source.normal, |_| Vec3::Y);
                        let mut vertex = Vertex::new2(
                            source.position,
                            source.uv,
                            shaded(normal.normalize_or_zero(), WHITE),
                        );
                        vertex.normal = offset.extend(0.0);
                        if let Some(prop) = scenery.prop {
                            prop_vertices.push(PropVertex {
                                index,
                                prop,
                                original: vertex,
                                pole_stump: scenery.pole_stump,
                            });
                        }
                        vertex
                    })
                    .collect();
                meshes.push(SceneryBatch {
                    mesh: Mesh {
                        indices: (0..vertices.len() as u16).collect(),
                        vertices,
                        texture: Some(texture.clone()),
                    },
                    prop_vertices,
                    min,
                    max,
                    double_sided,
                });
            }
        }
    }
    Ok(meshes)
}

fn preview_parts_206<'a>(
    game: &Path,
    archive: &'a [u8],
    name: &str,
    kind: CarPartsKind,
) -> Result<(CarParts, CarMaterials<'a>)> {
    let data = decode(&game.join("Game/Cars").join(name))?;
    let model = car::export_preview_206(&data)?;
    let materials = car_materials(&model, archive)?;
    let parts = car_parts(&model.obj, &materials, true, kind)
        .map_err(|error| format!("{name} : {error}"))?;
    Ok((parts, materials))
}

pub(super) fn load_race_206<'a>(
    game: &Path,
    archive: &'a [u8],
    tires: super::Tires,
) -> Result<(CarGeometry, CarMaterials<'a>)> {
    let (normal, complete) = MODELS_206[0];
    let data = decode(&game.join("Game/Cars").join(normal))?;
    let model = car::export_206(&data, "peugeot-206.mtl")?;
    let mut materials = car_materials(&model, archive)?;
    let variant = wheel_variant_206(tires);
    if variant == 0 {
        return Ok((car_geometry(&model.obj, &materials)?, materials));
    }
    let base = car_parts(&model.obj, &materials, true, complete)?;
    let (name, kind) = MODELS_206[variant];
    let (wheels, wheel_materials) = preview_parts_206(game, archive, name, kind)?;
    materials.textures.extend(wheel_materials.textures);
    let geometry = build_car_geometry(base, &materials, None, Some(wheels))?;
    Ok((geometry, materials))
}

pub(super) fn validate_206_preview(game: &Path, archive: &[u8]) -> Result<()> {
    for (name, kind) in MODELS_206 {
        let (_, materials) = preview_parts_206(game, archive, name, kind)?;
        for (texture, bytes) in materials.textures {
            validate_car_texture(bytes)
                .map_err(|error| format!("{name}, texture {texture} : {error}"))?;
        }
    }
    Ok(())
}

fn car_parts(
    obj: &[u8],
    source: &CarMaterials<'_>,
    legacy_axes: bool,
    kind: CarPartsKind,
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
        let alpha = match material.map(|material| material.name.as_str()) {
            Some(
                "ap2glidf" | "ap2glodf" | "alsglidf" | "alsglodf" | "amcglidf" | "amcglodf"
                | "sdk_glass",
            ) => Alpha::Glass,
            Some(crate::car::EXHAUST_MATERIAL) => Alpha::Mask,
            _ => Alpha::Opaque,
        };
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
                let color = shaded(to_world(normal).normalize_or_zero(), tint);
                Vertex::new2(position, vec2(uv[0], 1.0 - uv[1]), color)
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
        parts.push(PartGeometry {
            vertices,
            indices,
            texture,
            alpha,
            mount: PartMount {
                wheel,
                pivot: Vec3::ZERO,
            },
        });
    }
    let centers = std::array::from_fn::<_, 4, _>(|i| (minimum[i] + maximum[i]) * 0.5);
    if centers.iter().any(|center| !center.is_finite()) {
        return Err("Les objets roue_1 à roue_4 sont requis".into());
    }
    let radii = std::array::from_fn(|i| (maximum[i].y - minimum[i].y) * 0.5);
    if radii.iter().any(|&radius| radius <= 0.0)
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
    })
}

pub(super) fn car_geometry(obj: &[u8], source: &CarMaterials<'_>) -> Result<CarGeometry> {
    car_geometry_for(obj, source, None)
}

fn rear_fender_lift(position: Vec3, hub: Vec3, radius: f32) -> f32 {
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

pub(super) fn car_geometry_for(
    obj: &[u8],
    source: &CarMaterials<'_>,
    package: Option<&Package>,
) -> Result<CarGeometry> {
    let parts = car_parts(
        obj,
        source,
        package.is_none_or(|package| package.vehicle.legacy_axes()),
        CarPartsKind::Complete,
    )?;
    build_car_geometry(parts, source, package, None)
}

fn build_car_geometry(
    base: CarParts,
    source: &CarMaterials<'_>,
    package: Option<&Package>,
    alternate_wheels: Option<CarParts>,
) -> Result<CarGeometry> {
    let CarParts {
        meshes: mut parts,
        mut centers,
        mut radii,
    } = base;
    let (axles, exhaust_position) = if let Some(package) = package {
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
        let mut axles = Axles::from_chassis(centers, radii, vehicle.chassis)
            .with_profile(&package.suspension)?;
        axles.underbody = vehicle.underbody(&axles);
        (axles, vehicle.exhaust())
    } else {
        for part in parts.iter_mut().filter(|part| part.mount.wheel.is_none()) {
            for vertex in &mut part.vertices {
                vertex.position.y += super::BODY_VERTICAL_OFFSET;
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
    }
    let body_offset = package.map_or(0.0, |package| package.vehicle.body_offset_m);
    for part in &mut parts {
        if let Some(index) = part.mount.wheel {
            let center = part.mount.pivot;
            let scale = axles.wheels[index].static_radius() / radii[index];
            let scale = vec3(1.0, scale, scale);
            for vertex in &mut part.vertices {
                vertex.position = centers[index] + (vertex.position - center) * scale;
            }
            part.mount.pivot = centers[index];
        } else {
            for vertex in &mut part.vertices {
                vertex.position.y += body_offset;
            }
        }
    }
    let mut collision_parts = Vec::with_capacity(parts.len());
    for part in &parts {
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
        for part in parts.iter_mut().filter(|part| part.mount.wheel.is_none()) {
            for vertex in &mut part.vertices {
                let arch_weight = if fender_lift > 0.0 {
                    let hub = centers[if vertex.position.x >= 0.0 { 2 } else { 3 }];
                    rear_fender_lift(vertex.position - Vec3::Y * body_offset, hub, rear_radius)
                } else {
                    0.0
                };
                vertex.position.y += lift + arch_weight * fender_lift;
            }
        }
    }
    Ok(CarGeometry {
        axles,
        collider: CarCollider::new(collision_parts),
        exhaust_position,
        parts,
    })
}

fn material(blend: bool, cull_face: CullFace) -> Result<Material> {
    let blend = blend.then_some(BlendFactor::OneMinusValue(BlendValue::SourceAlpha));
    material_with_blend(blend, cull_face)
}

fn material_with_blend(blend: Option<BlendFactor>, cull_face: CullFace) -> Result<Material> {
    Ok(load_material(
        ShaderSource::Glsl {
            vertex: VERTEX_SHADER,
            fragment: FRAGMENT_SHADER,
        },
        MaterialParams {
            pipeline_params: PipelineParams {
                depth_test: Comparison::LessOrEqual,
                cull_face,
                // Miniquad's OpenGL backend enables depth testing through this flag.
                depth_write: true,
                color_blend: blend.map(|destination| {
                    BlendState::new(
                        Equation::Add,
                        BlendFactor::Value(BlendValue::SourceAlpha),
                        destination,
                    )
                }),
                ..Default::default()
            },
            uniforms: vec![
                UniformDesc::new("alpha_mode", UniformType::Float1),
                UniformDesc::new("terrain_wetness", UniformType::Float1),
                UniformDesc::new("billboard_right", UniformType::Float3),
                UniformDesc::new("billboard_forward", UniformType::Float3),
            ],
            ..Default::default()
        },
    )?)
}

fn draw_car_parts<'a>(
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
        material.set_uniform("alpha_mode", alpha as i32 as f32);
        for part in parts.clone().filter(|part| part.alpha == alpha) {
            draw_mesh(&part.mesh);
        }
    }
    gl_use_default_material();
}

const SHADOW_SEGMENTS: u16 = 20;

fn shadow_mesh() -> Mesh {
    let indices = (0..SHADOW_SEGMENTS)
        .flat_map(|i| {
            let j = (i + 1) % SHADOW_SEGMENTS;
            let outer_i = i + SHADOW_SEGMENTS;
            let outer_j = j + SHADOW_SEGMENTS;
            [
                i,
                j,
                2 * SHADOW_SEGMENTS,
                i,
                outer_i,
                outer_j,
                i,
                outer_j,
                j,
            ]
        })
        .collect();
    Mesh {
        vertices: vec![
            Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE);
            usize::from(2 * SHADOW_SEGMENTS + 1)
        ],
        indices,
        texture: None,
    }
}

impl Scene {
    pub fn new(
        stage: StageModel,
        car: CarGeometry,
        materials: CarMaterials<'_>,
        game: &Path,
    ) -> Result<Self> {
        gl_set_drawcall_buffer_capacity(TERRAIN_BATCH * 4 + 1, TERRAIN_BATCH * 4 + 1);
        let mut textures = HashMap::new();
        for (name, bytes) in materials.textures {
            textures.insert(name, car_texture(bytes)?);
        }
        let parts: Vec<_> = car
            .parts
            .into_iter()
            .map(|part| Part::load(part, &textures))
            .collect::<Result<_>>()?;
        let common = decode(&game.join("Game/Bigfiles/common.bfl"))?;
        let entries = archive(&common)?;
        let effects = EffectsRenderer::new(&entries)?;
        let exhaust = car
            .exhaust_position
            .map(|position| ExhaustVisuals::load(game, &entries, position))
            .transpose()?;
        let glass_faces = parts
            .iter()
            .enumerate()
            .filter(|(_, part)| part.alpha == Alpha::Glass)
            .map(|(index, part)| {
                let faces = part
                    .mesh
                    .indices
                    .chunks_exact(3)
                    .map(|tri| {
                        let tri = [tri[0], tri[1], tri[2]];
                        let [a, b, c] = tri.map(|i| part.local[usize::from(i)].position);
                        (tri, window_zone((a + b + c) / 3.0))
                    })
                    .collect();
                (index, faces)
            })
            .collect();
        let rain_surfaces = body_rain_points(&parts);
        // Car +X is left. Keep the pair nearly balanced even at the edge of the car.
        let exhaust_pan = car.exhaust_position.map_or(0.0, |position| {
            0.25 * (-position.x / car.axles.half_track).clamp(-1.0, 1.0)
        });
        Ok(Self {
            axles: car.axles,
            collider: car.collider,
            exhaust_pan,
            rain_surfaces,
            #[cfg(feature = "acoustics")]
            exhaust_position: car.exhaust_position,
            terrain: stage_meshes(stage.ground)?,
            scenery: scenery_meshes(stage.scenery)?,
            prop_transforms: Vec::new(),
            car: parts,
            shadow: shadow_mesh(),
            solid: material(false, CullFace::Nothing)?,
            scenery_front_faces: material(false, CullFace::Back)?,
            transparent: material(true, CullFace::Nothing)?,
            exhaust,
            effects,
            glass_faces,
            broken_windows: [false; 4],
        })
    }

    pub fn advance_exhaust(&mut self, car: &Car, elapsed: &mut f32) {
        *elapsed += STEP;
        if *elapsed >= EXHAUST_TICK {
            *elapsed -= EXHAUST_TICK;
            if let Some(exhaust) = &mut self.exhaust {
                exhaust.tick(car);
            }
        }
    }

    pub fn trigger_exhaust(&mut self, ticks: u8) {
        if ticks > 0
            && let Some(exhaust) = &mut self.exhaust
        {
            exhaust.burst = ticks;
        }
    }

    pub fn reset_exhaust(&mut self) {
        if let Some(exhaust) = &mut self.exhaust {
            exhaust.burst = 0;
            exhaust.glow = 0.0;
            exhaust.particles.clear();
        }
    }

    pub fn draw(
        &mut self,
        car: &Car,
        terrain: &Terrain,
        eye: Vec3,
        billboard: BillboardBasis,
        props: &[Prop],
        fraction: f32,
        exhaust_fraction: f32,
        effects: &Effects,
        view_forward: Vec3,
    ) -> usize {
        self.solid
            .set_uniform("alpha_mode", Alpha::Opaque as i32 as f32);
        self.solid.set_uniform("terrain_wetness", effects.wetness());
        gl_use_material(&self.solid);
        draw_plane(
            track_to_world(vec3(850.0, -0.7, 750.0)),
            vec2(1500.0, 1500.0),
            None,
            color_u8!(97, 117, 90, 255),
        );
        for mesh in &self.terrain {
            draw_mesh(mesh);
        }
        self.solid.set_uniform("terrain_wetness", 0.0_f32);
        self.effects.draw_marks(effects, eye);

        self.prop_transforms.clear();
        self.prop_transforms
            .extend(props.iter().map(|prop| prop.transform(billboard, fraction)));
        for (double_sided, material) in [(false, &self.scenery_front_faces), (true, &self.solid)] {
            gl_use_material(material);
            material.set_uniform("billboard_right", billboard.right());
            material.set_uniform("billboard_forward", billboard.forward());
            material.set_uniform("alpha_mode", Alpha::Mask as i32 as f32);
            for batch in self
                .scenery
                .iter_mut()
                .filter(|batch| batch.double_sided == double_sided)
            {
                if batch.update_props(&self.prop_transforms, eye.xz()) {
                    draw_mesh(&batch.mesh);
                }
            }
        }

        let ground_height = car.position.y - self.axles.static_ride_height();
        let forward = car.forward();
        let left = -forward.perp();
        let center = car.position.xz();
        for (i, vertex) in self.shadow.vertices.iter_mut().enumerate() {
            let segments = usize::from(SHADOW_SEGMENTS);
            let ring = i / segments;
            let angle = (i % segments) as f32 * std::f32::consts::TAU / f32::from(SHADOW_SEGMENTS);
            let (scale, alpha) = [(0.68, 84), (1.0, 0), (0.0, 115)][ring];
            let offset = forward * angle.cos() * 2.12 + left * angle.sin() * 1.08;
            let point = center + offset * scale;
            let height = terrain
                .ground(point, ground_height)
                .map_or(ground_height, |hit| hit.height);
            *vertex = Vertex::new2(
                vec3(point.x, height + 0.025, point.y),
                Vec2::ZERO,
                color_u8!(28, 29, 24, alpha),
            );
        }
        gl_use_material(&self.transparent);
        self.transparent
            .set_uniform("alpha_mode", Alpha::Glass as i32 as f32);
        draw_mesh(&self.shadow);

        let broken = effects.broken_windows();
        if self.broken_windows != broken {
            for (index, faces) in &self.glass_faces {
                let indices = &mut self.car[*index].mesh.indices;
                indices.clear();
                for (triangle, zone) in faces {
                    if !broken[*zone] {
                        indices.extend(triangle);
                    }
                }
            }
            self.broken_windows = broken;
        }
        let pose = car.pose();
        for part in &mut self.car {
            let (origin, rotation) = pose.part_transform(part.mount);
            for (vertex, local) in part.mesh.vertices.iter_mut().zip(&part.local) {
                vertex.position = origin + rotation * local.position;
            }
        }

        draw_car_parts(self.car.iter(), &self.solid, &self.transparent);
        if let Some(exhaust) = &mut self.exhaust {
            exhaust.draw(pose, eye, exhaust_fraction, &self.transparent);
        }
        self.effects
            .draw(effects, pose, eye, view_forward, fraction)
    }
}

fn body_rain_points(parts: &[Part]) -> Vec<Vec3> {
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

struct ExhaustVisuals {
    position: Vec3,
    direction: Vec3,
    glow_size: f32,
    flame: [Texture2D; 4],
    smoke: Texture2D,
    dense_smoke: Texture2D,
    halo: Texture2D,
    additive: Material,
    quad: Mesh,
    particles: Vec<ExhaustParticle>,
    burst: u8,
    glow: f32,
}

struct ExhaustParticle {
    position: Vec3,
    step: Vec3,
    size: f32,
    age: u16,
    flame: bool,
    dense: bool,
}

fn exhaust_direction_and_size(cin: &[u8]) -> Result<(Vec3, f32)> {
    let lights = usize::from(u16_at(cin, 0)?);
    let count = u32_at(cin, lights)? as usize;
    let points = cin
        .get(lights + 4..)
        .ok_or("Section de feux CIN tronquée")?;
    if count > points.len() / 40 {
        return Err("Points de feux CIN tronqués".into());
    }
    let point = points
        .chunks_exact(40)
        .take(count)
        .find(|point| point[32] == 9)
        .ok_or("Émetteur d’échappement absent de 206.cin")?;
    let fixed = |offset| -> Result<f32> { Ok(u32_at(point, offset)? as i32 as f32 / 65_536.0) };
    Ok((vec3(-fixed(20)?, fixed(16)?, fixed(12)?), fixed(24)?))
}

impl ExhaustVisuals {
    fn load(
        game: &Path,
        entries: &std::collections::BTreeMap<&str, &[u8]>,
        position: Vec3,
    ) -> Result<Self> {
        let (direction, glow_size) =
            exhaust_direction_and_size(&decode(&game.join("Game/Cars/206.cin"))?)?;
        let texture = |name: &str| {
            dds_texture(
                entries
                    .get(name)
                    .ok_or_else(|| format!("{name} absent de common.bfl"))?,
            )
        };
        Ok(Self {
            position,
            direction,
            glow_size,
            flame: [
                texture("de_001.dds")?,
                texture("de_002.dds")?,
                texture("de_003.dds")?,
                texture("de_004.dds")?,
            ],
            smoke: texture("exhst03.dds")?,
            dense_smoke: texture("exhst02.dds")?,
            halo: texture("hazdlite.dds")?,
            additive: material_with_blend(Some(BlendFactor::One), CullFace::Nothing)?,
            quad: Mesh {
                vertices: vec![Vertex::new2(Vec3::ZERO, Vec2::ZERO, WHITE); 4],
                indices: vec![0, 1, 2, 0, 2, 3],
                texture: None,
            },
            particles: Vec::with_capacity(16),
            burst: 0,
            glow: 0.0,
        })
    }

    fn tick(&mut self, car: &Car) {
        for particle in &mut self.particles {
            particle.age += 1;
            if !particle.flame {
                particle.step *= 0.99;
                particle.step.y -= 6.0 / 65_536.0;
            }
            particle.position += particle.step;
        }
        self.particles.retain(|p| {
            p.age
                < if p.flame {
                    4
                } else if p.dense {
                    24
                } else {
                    10
                }
        });
        let pose = car.pose();
        let position = pose.position + pose.rotation * (self.position + self.direction * 0.02);
        let rpm = car.powertrain.engine.rpm();
        let jet =
            pose.rotation * self.direction * (0.01 * 9.543 * rpm / super::engine::REDLINE_RPM);
        let spread = || {
            vec3(
                rand::gen_range(-0.01, 0.01),
                rand::gen_range(-0.01, 0.01),
                rand::gen_range(-0.01, 0.01),
            )
        };
        let engine = &car.powertrain.engine;
        let dense =
            engine.spec.turbo && engine.combustion > 0.70 && rpm > engine.spec.redline_rpm * 0.57;
        if dense || (jet.length() > 0.008 && car.velocity.length() < 2.0) {
            let velocity = vec3(car.velocity.x, 0.0, car.velocity.y);
            self.particles.push(ExhaustParticle {
                position,
                step: jet + velocity * (EXHAUST_TICK * 0.22) + spread(),
                size: if dense { 0.065 } else { 0.025 },
                age: 0,
                flame: false,
                dense,
            });
        }
        self.glow = 0.0;
        if self.burst > 0 {
            self.burst -= 1;
            self.glow = rand::gen_range(0.0, 1.0);
            self.particles.push(ExhaustParticle {
                position,
                step: jet + spread(),
                size: rand::gen_range(0.1, 0.2),
                age: 0,
                flame: true,
                dense: false,
            });
        }
    }

    fn draw(
        &mut self,
        pose: super::obstacles::CarPose,
        eye: Vec3,
        fraction: f32,
        alpha: &Material,
    ) {
        alpha.set_uniform("alpha_mode", Alpha::Glass as i32 as f32);
        self.additive
            .set_uniform("alpha_mode", Alpha::Emissive as i32 as f32);
        for p in self.particles.iter() {
            let age = f32::from(p.age) + fraction;
            let (texture, size, opacity) = if p.flame {
                gl_use_material(&self.additive);
                (&self.flame[p.age as usize], p.size, 254.0 / 255.0)
            } else if p.dense {
                gl_use_material(alpha);
                (
                    &self.dense_smoke,
                    p.size + age * 0.038,
                    (0.31 * (1.0 - age / 24.0)).max(0.0),
                )
            } else {
                gl_use_material(alpha);
                (
                    &self.smoke,
                    p.size + age * 0.022,
                    (30.0 - 3.0 * age).max(0.0) / 255.0,
                )
            };
            let position = p.position + p.step * fraction;
            draw_exhaust_sprite(&mut self.quad, texture, position, eye, size, opacity);
        }
        if self.glow > 0.0 {
            gl_use_material(&self.additive);
            let position = pose.position + pose.rotation * (self.position + self.direction * 0.012);
            let facing = (eye - position)
                .normalize_or_zero()
                .dot(pose.rotation * self.direction)
                .max(0.0);
            draw_exhaust_sprite(
                &mut self.quad,
                &self.halo,
                position,
                eye,
                self.glow_size,
                self.glow * facing,
            );
        }
        gl_use_default_material();
    }
}

fn draw_exhaust_sprite(
    quad: &mut Mesh,
    texture: &Texture2D,
    position: Vec3,
    eye: Vec3,
    size: f32,
    opacity: f32,
) {
    let facing = (eye - position).normalize_or_zero();
    let right = Vec3::Y.cross(facing).normalize_or_zero() * size;
    let up = facing.cross(right);
    let color = Color::new(1.0, 1.0, 1.0, opacity);
    for (vertex, (x, y)) in
        quad.vertices
            .iter_mut()
            .zip([(-1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)])
    {
        *vertex = Vertex::new2(
            position + right * x + up * y,
            vec2(0.5 + x * 0.5, 0.5 - y * 0.5),
            color,
        );
    }
    quad.texture = Some(texture.clone());
    draw_mesh(quad);
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn installed_206_race_uses_asphalt_rims_for_both_tarmac_compounds() -> Result<()> {
    use super::Tires;

    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let archive = decode(&game.join("Game/Cars/206a1.bfl"))?;
    let (gravel, _) = load_race_206(&game, &archive, Tires::DryGravel)?;
    for tires in [Tires::DryTarmac, Tires::WetTarmac] {
        let (asphalt, materials) = load_race_206(&game, &archive, tires)?;
        assert_eq!(
            asphalt.collider.body_points(),
            gravel.collider.body_points()
        );
        assert_eq!(asphalt.axles.ride_height, gravel.axles.ride_height);
        for (i, strut) in asphalt.axles.wheels.iter().enumerate() {
            let wheel_parts: Vec<_> = asphalt
                .parts
                .iter()
                .filter(|part| part.mount.wheel == Some(i))
                .collect();
            assert!(
                wheel_parts
                    .iter()
                    .any(|part| part.texture.starts_with("ap2lw"))
            );
            let mut bottom = f32::INFINITY;
            for part in wheel_parts {
                assert!(!part.texture.starts_with("ap2nw"), "{}", part.texture);
                assert!(materials.textures.contains_key(&part.texture));
                assert_eq!(part.mount.pivot, gravel.axles.wheels[i].hub);
                for vertex in &part.vertices {
                    bottom = bottom.min(vertex.position.y);
                }
            }
            assert!((strut.hub.y - bottom - strut.static_radius()).abs() < 1e-6);
        }
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn installed_sdk_exhaust_masks_remove_the_transparent_corners() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    for (id, texture, face_count) in [("mini", "amcdbodf.dds", 1), ("stratos", "alsdbodf.dds", 2)] {
        let package = Package::load(&game, id)?;
        let (geometry, source) = package.model()?;
        let mask = TextureMask::load(source.textures[texture])?;
        let mut masked_faces = 0;
        for part in geometry
            .parts
            .iter()
            .filter(|part| matches!(part.alpha, Alpha::Mask))
        {
            assert_eq!(part.texture, texture);
            assert!(part.mount.wheel.is_none());
            for face in part.indices.chunks_exact(3) {
                let triangle = std::array::from_fn(|i| {
                    let vertex = &part.vertices[usize::from(face[i])];
                    TexturedVertex {
                        position: vertex.position,
                        uv: vertex.uv,
                    }
                });
                let area = |[a, b, c]: [Vec3; 3]| (b - a).cross(c - a).length();
                let mut solid_area = 0.0;
                mask.clip(triangle, |clipped| solid_area += area(clipped));
                let solid_share = solid_area / area(triangle.map(|vertex| vertex.position));
                assert!((0.35..0.8).contains(&solid_share), "{id}: {solid_share}");
                masked_faces += 1;
            }
        }
        assert_eq!(masked_faces, face_count, "{id}");
    }
    Ok(())
}

#[test]
#[ignore = "requiert les données de l’installation PC"]
fn stratos_body_lift_only_moves_visible_body_vertices() -> Result<()> {
    let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
    let mut package = Package::load(&game, "stratos")?;
    let offset = package.vehicle.body_visual_offset_m;
    assert!(offset > 0.0);
    let fender_lift = package.vehicle.rear_fender_visual_lift_m;
    assert!(fender_lift > 0.0);
    let (shaped, _) = package.model()?;
    package.vehicle.rear_fender_visual_lift_m = 0.0;
    let (lifted, _) = package.model()?;
    package.vehicle.body_visual_offset_m = 0.0;
    let (original, _) = package.model()?;

    assert_eq!(lifted.axles.center_of_mass, original.axles.center_of_mass);
    assert_eq!(lifted.axles.underbody, original.axles.underbody);
    assert_eq!(lifted.axles.ride_height, original.axles.ride_height);
    assert_eq!(
        lifted.collider.body_points(),
        original.collider.body_points()
    );
    assert_eq!(
        shaped.collider.body_points(),
        original.collider.body_points()
    );
    assert_eq!(lifted.parts.len(), original.parts.len());
    let mut arches_moved = [false; 2];
    for ((after, before), shaped) in lifted.parts.iter().zip(&original.parts).zip(&shaped.parts) {
        assert_eq!(after.mount.pivot, before.mount.pivot);
        assert_eq!(shaped.mount.pivot, before.mount.pivot);
        assert_eq!(after.vertices.len(), before.vertices.len());
        let lift = if before.mount.wheel.is_none() {
            Vec3::Y * offset
        } else {
            Vec3::ZERO
        };
        for ((after, before), shaped_vertex) in after
            .vertices
            .iter()
            .zip(&before.vertices)
            .zip(&shaped.vertices)
        {
            assert!(after.position.abs_diff_eq(before.position + lift, 1e-6));
            let delta = shaped_vertex.position - after.position;
            assert_eq!(delta.xz(), Vec2::ZERO);
            assert!((0.0..=fender_lift + 1e-6).contains(&delta.y));
            if delta.y != 0.0 {
                assert!(shaped.mount.wheel.is_none() && before.position.z < -0.6);
                arches_moved[usize::from(before.position.x < 0.0)] = true;
            }
        }
    }
    assert_eq!(arches_moved, [true; 2]);
    Ok(())
}
