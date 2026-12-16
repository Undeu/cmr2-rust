mod classify;

use glam::*;
use std::collections::BTreeMap;

use self::classify::{
    forest_trunks, is_continuous_barrier, is_shrub, is_start_cable, pole_family, pole_profile,
};
use super::{
    obstacles::Obstacles,
    poles::{PoleFace, split_pole_with_profile},
    props::Prop,
    terrain::RoadCable,
    texture_mask::{TextureMask, TexturedVertex},
    track_to_world,
};
use crate::{
    Result,
    car::{HEADER_SIZE, MESH_SIZE, NODE_SIZE, TRIANGLE_SIZE, VERTEX_SIZE, records, texture_names},
    field, u16_at, u32_at,
};

const SECTOR_SIZE: usize = 0x88;
const PORTAL_SIZE: usize = 0x1c;
const OBJECT_SIZE: usize = 0xa0;
pub(super) const SCENERY_CELL_SIZE: f32 = 128.0;
const TERRAIN_WALL_MAX_NORMAL_Y: f32 = 0.35;
const TERRAIN_WALL_MIN_HEIGHT_M: f32 = 0.30;
const START_CABLE_HALF_WIDTH_M: f32 = 0.075;
const START_CABLE_HEIGHT_M: f32 = 0.014;
const SKY_HORIZON_Y: f32 = 50.0;
const SKY_SCALE: f32 = 0.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct HorizonPalette {
    pub zenith: [u8; 3],
    pub horizon: [u8; 3],
    pub sun: [u8; 4],
    pub haze: [u8; 3],
    pub sun_tint: [u8; 3],
    pub fog_tint: [u8; 3],
}

#[derive(Clone, Debug)]
pub(super) struct HorizonPalettes {
    pub clear: HorizonPalette,
    pub cloudy: HorizonPalette,
    pub storm: HorizonPalette,
    pub blizzard: HorizonPalette,
}

impl Default for HorizonPalettes {
    fn default() -> Self {
        // Exact CMR2 midday (`1200*.hor`) palettes from Finland 1.
        Self {
            clear: HorizonPalette {
                zenith: [33, 134, 255],
                horizon: [195, 235, 255],
                sun: [255, 245, 245, 255],
                haze: [144, 163, 166],
                sun_tint: [255, 255, 245],
                fog_tint: [130, 130, 140],
            },
            cloudy: HorizonPalette {
                zenith: [63, 74, 105],
                horizon: [155, 155, 156],
                sun: [255, 245, 245, 0],
                haze: [144, 123, 116],
                sun_tint: [255, 255, 215],
                fog_tint: [180, 190, 200],
            },
            storm: HorizonPalette {
                zenith: [43, 44, 75],
                horizon: [65, 65, 85],
                sun: [255, 255, 255, 0],
                haze: [255, 255, 255],
                sun_tint: [255, 255, 255],
                fog_tint: [106, 105, 116],
            },
            blizzard: HorizonPalette {
                zenith: [63, 74, 105],
                horizon: [215, 215, 215],
                sun: [255, 245, 245, 0],
                haze: [123, 123, 123],
                sun_tint: [215, 215, 215],
                fog_tint: [180, 190, 200],
            },
        }
    }
}

pub(super) struct HorizonMaterial {
    pub texture: Vec<u8>,
    pub vertices: Vec<StageVertex>,
}

pub(super) struct StageSky {
    pub horizon_meshes: Vec<HorizonMaterial>,
    pub sun_texture: Option<Vec<u8>>,
    pub palettes: HorizonPalettes,
}

#[derive(Clone, Copy)]
pub(super) struct StageVertex {
    pub position: Vec3,
    pub normal: Vec3,
    pub uv: Vec2,
}

pub(super) struct StageModel {
    pub ground: Vec<GroundMaterial>,
    pub scenery: Vec<SceneryMaterial>,
    pub props: Vec<Prop>,
    pub road_cables: Vec<RoadCable>,
    pub sky: Option<StageSky>,
}

pub(super) struct GroundMaterial {
    pub repeat: bool,
    pub texture: Vec<u8>,
    pub vertices: Vec<StageVertex>,
}

pub(super) struct SceneryVertex {
    pub vertex: StageVertex,
    // Scaled mesh coordinates for a billboard; vertex.position is then its anchor.
    pub billboard_offset: Option<Vec3>,
    pub prop: Option<usize>,
    pub pole_stump: bool,
}

pub(super) struct SceneryMaterial {
    pub texture: Vec<u8>,
    pub cells: BTreeMap<(i32, i32, bool), Vec<SceneryVertex>>,
}

struct MeshData<'a> {
    triangles: &'a [u8],
    vertices: &'a [u8],
}

impl<'a> MeshData<'a> {
    fn load(data: &'a [u8], start: usize) -> Result<Self> {
        let triangles = records(data, start, u32_at(data, 0x20)? as usize, TRIANGLE_SIZE)?;
        let vertices = records(
            data,
            start + triangles.len(),
            u32_at(data, 0x14)? as usize,
            VERTEX_SIZE,
        )?;
        Ok(Self {
            triangles,
            vertices,
        })
    }

    fn mesh(&self, mesh: &[u8]) -> Result<(&'a [u8], &'a [u8])> {
        if mesh[0x113] != 1 {
            return Err("Niveau de détail inattendu dans le décor C3D".into());
        }
        let vertices = records(
            self.vertices,
            u32_at(mesh, 0x0c)? as usize,
            u32_at(mesh, 0x10)? as usize,
            VERTEX_SIZE,
        )?;
        let triangles = records(
            self.triangles,
            u32_at(mesh, 0x24)? as usize,
            u32_at(mesh, 0x28)? as usize,
            TRIANGLE_SIZE,
        )?;
        Ok((triangles, vertices))
    }
}

impl StageModel {
    pub fn load(
        entries: &BTreeMap<&str, &[u8]>,
        textures: &BTreeMap<&str, &[u8]>,
    ) -> Result<(Self, Obstacles)> {
        let entry = |name| {
            entries
                .get(name)
                .copied()
                .ok_or_else(|| format!("{name} absent de l’archive de spéciale"))
        };
        let ground = ground_materials(entry("temp.c3d")?, textures)?;
        let mut scenery = BTreeMap::new();
        let mut obstacles = Obstacles::default();
        for material in &ground {
            let mut mask: Option<TextureMask> = None;
            for tri in material.vertices.chunks_exact(3) {
                let [a, b, c] = [tri[0].position, tri[1].position, tri[2].position];
                let normal = (b - a).cross(c - a);
                let len_sq = normal.length_squared();
                let dy = a.y.max(b.y).max(c.y) - a.y.min(b.y).min(c.y);
                if len_sq > 1e-8
                    && (normal.y / len_sq.sqrt()).abs() < TERRAIN_WALL_MAX_NORMAL_Y
                    && dy >= TERRAIN_WALL_MIN_HEIGHT_M
                {
                    let mask = match &mut mask {
                        Some(mask) => mask,
                        None => mask.insert(TextureMask::load(&material.texture)?),
                    };
                    let textured = [0, 1, 2].map(|i| TexturedVertex {
                        position: tri[i].position,
                        uv: tri[i].uv,
                    });
                    mask.clip(textured, |face| obstacles.insert(face, None));
                }
            }
        }
        let mut masks = BTreeMap::new();
        let mut props = Vec::new();
        let mut road_cables = Vec::new();
        for (name, backdrops) in [("temp.obj", false), ("temp.sht", true)] {
            let count = load_objects(
                entry(name)?,
                textures,
                &mut scenery,
                &mut obstacles,
                &mut masks,
                &mut props,
                &mut road_cables,
                backdrops,
            )
            .map_err(|error| format!("{name} : {error}"))?;
            if std::env::var_os("CMR2_VERBOSE").is_some() {
                eprintln!("Spéciale PC : {count} objets avec collision dans {name}");
            }
        }
        let sky = if let Some(&gro_data) = entries.get("temp.gro") {
            let horizon_meshes = load_horizon_meshes(gro_data, textures)
                .map_err(|error| format!("temp.gro : {error}"))?;
            let sun_texture = textures.get("sun_004.dds").map(|bytes| bytes.to_vec());
            let palettes = load_horizon_palettes(entries);
            Some(StageSky {
                horizon_meshes,
                sun_texture,
                palettes,
            })
        } else {
            None
        };
        let model = Self {
            ground,
            scenery: scenery.into_values().collect(),
            props,
            road_cables,
            sky,
        };
        Ok((model, obstacles))
    }
}

fn ground_materials(data: &[u8], textures: &BTreeMap<&str, &[u8]>) -> Result<Vec<GroundMaterial>> {
    if field::<4>(data, 0)? != *b"PP_F" || u16_at(data, 0x18)? != 0 || u16_at(data, 0x1c)? != 0 {
        return Err("Le C3D du sol doit contenir des secteurs sans objets".into());
    }
    let mesh_count = usize::from(u16_at(data, 0x1a)?);
    let sector_count = usize::from(u16_at(data, 0x1e)?);
    let portal_count = usize::from(u16_at(data, 0x28)?);
    let meshes = records(data, HEADER_SIZE, mesh_count, MESH_SIZE)?;
    let sectors = records(data, HEADER_SIZE + meshes.len(), sector_count, SECTOR_SIZE)?;
    let triangle_start = HEADER_SIZE + meshes.len() + sectors.len() + portal_count * PORTAL_SIZE;
    let geometry = MeshData::load(data, triangle_start)?;

    let names = texture_names(data)?;
    let mut materials = names
        .iter()
        .map(|name| {
            Ok(GroundMaterial {
                repeat: false,
                texture: texture_bytes(textures, name)?.to_vec(),
                vertices: Vec::new(),
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let mut drawn = vec![false; mesh_count];
    for sector in sectors.chunks_exact(SECTOR_SIZE) {
        let mesh_offset = u32_at(sector, 0x10)?;
        if mesh_offset == u32::MAX {
            continue;
        }
        let mesh_offset = mesh_offset as usize;
        if !mesh_offset.is_multiple_of(MESH_SIZE) {
            return Err("Décalage de maillage de secteur invalide".into());
        }
        let mesh = records(meshes, mesh_offset, 1, MESH_SIZE)?;
        if std::mem::replace(&mut drawn[mesh_offset / MESH_SIZE], true) {
            continue;
        }
        let (local_triangles, local_vertices) = geometry.mesh(mesh)?;
        for face in local_triangles.chunks_exact(TRIANGLE_SIZE) {
            let mat_idx = u32_at(face, 4)? as usize;
            // `invis.dds` (used e.g. in fin03 temp.c3d) is fully transparent and must not be
            // drawn in the opaque terrain pass.
            if names
                .get(mat_idx)
                .is_some_and(|name| name.eq_ignore_ascii_case("invis"))
            {
                continue;
            }
            let material = materials
                .get_mut(mat_idx)
                .ok_or("Indice de texture du sol hors limites")?;
            let mut triangle = read_triangle(face, local_vertices)?;
            reflect_triangle(&mut triangle);
            repair_triangle_normals(&mut triangle, false);
            material.vertices.extend(triangle);
        }
    }
    if materials
        .iter()
        .all(|material| material.vertices.is_empty())
    {
        return Err("Aucun secteur de sol dans temp.c3d".into());
    }
    Ok(materials)
}

struct ParsedObject {
    cell: IVec2,
    flags: u32,
    billboard: Option<(Vec3, Vec3)>,
    faces: Vec<(usize, [StageVertex; 3])>,
}

struct ParsedObjectBank {
    texture_names: Vec<String>,
    objects: Vec<ParsedObject>,
}

fn parse_placed_objects(data: &[u8]) -> Result<ParsedObjectBank> {
    if field::<4>(data, 0)? != *b"PP_F"
        || [0x18, 0x1a, 0x1e, 0x28]
            .into_iter()
            .any(|offset| u16_at(data, offset).ok() != Some(0))
    {
        return Err("Le fichier de décor doit contenir des maillages d’objets placés".into());
    }
    let count = usize::from(u16_at(data, 0x1c)?);
    let meshes = records(data, HEADER_SIZE, count, MESH_SIZE)?;
    let objects_raw = records(data, HEADER_SIZE + meshes.len(), count, OBJECT_SIZE)?;
    let geometry = MeshData::load(data, HEADER_SIZE + meshes.len() + objects_raw.len())?;
    let names = texture_names(data)?;

    let fixed = |object: &[u8], offset| -> Result<f32> {
        Ok(i32::from_le_bytes(field(object, offset)?) as f32 / 65_536.0)
    };
    let mut objects = Vec::new();
    for object in objects_raw.chunks_exact(OBJECT_SIZE) {
        if object[0x14] == 0 {
            continue;
        }
        let mesh_offset = u32_at(object, 0x0c)? as usize;
        if !mesh_offset.is_multiple_of(MESH_SIZE) {
            return Err("Décalage de maillage d’objet invalide".into());
        }
        let mesh = records(meshes, mesh_offset, 1, MESH_SIZE)?;
        let (triangles, vertices) = geometry.mesh(mesh)?;
        let position = track_to_world(vec3(
            fixed(object, 0)?,
            fixed(object, 4)?,
            fixed(object, 8)?,
        ));
        let cell = (position.xz() / SCENERY_CELL_SIZE).floor().as_ivec2();
        let flags = u32_at(mesh, 0x30)?;
        // Flag 2 uses the camera basis. PC local +X points right on screen,
        // whereas the renderer's billboard basis places +X on screen left.
        let billboard = if flags & 2 != 0 {
            let scale = track_to_world(vec3(
                fixed(object, 0x18)?,
                fixed(object, 0x2c)?,
                fixed(object, 0x40)?,
            ));
            let anchor = track_to_world(vec3(
                fixed(object, 0x48)?,
                fixed(object, 0x4c)?,
                fixed(object, 0x50)?,
            ));
            Some((anchor, scale))
        } else {
            None
        };
        let faces = triangles
            .chunks_exact(TRIANGLE_SIZE)
            .filter_map(|face| {
                let mat_idx = match u32_at(face, 4) {
                    Ok(idx) => idx as usize,
                    Err(err) => return Some(Err(err.into())),
                };
                let Some(name) = names.get(mat_idx) else {
                    return Some(Err("Indice de texture du décor hors limites".into()));
                };
                if name.eq_ignore_ascii_case("invis") {
                    return None;
                }
                let mut triangle = match read_triangle(face, vertices) {
                    Ok(triangle) => triangle,
                    Err(err) => return Some(Err(err)),
                };
                if billboard.is_none() {
                    reflect_triangle(&mut triangle);
                }
                Some(Ok((mat_idx, triangle)))
            })
            .collect::<Result<Vec<_>>>()?;
        objects.push(ParsedObject {
            cell,
            flags,
            billboard,
            faces,
        });
    }
    Ok(ParsedObjectBank {
        texture_names: names,
        objects,
    })
}

fn extract_road_cables(
    mask: &TextureMask,
    triangle: [StageVertex; 3],
    road_cables: &mut Vec<RoadCable>,
) {
    let normal = (triangle[1].position - triangle[0].position)
        .cross(triangle[2].position - triangle[0].position);
    let len_sq = normal.length_squared();
    if len_sq <= 1e-8 || (normal.y / len_sq.sqrt()).abs() <= 0.9 {
        return;
    }
    let u_min = triangle[0].uv.x.min(triangle[1].uv.x).min(triangle[2].uv.x);
    let u_max = triangle[0].uv.x.max(triangle[1].uv.x).max(triangle[2].uv.x);
    for (u0, u1) in mask.vertical_u_bands(vec2(u_min, u_max)) {
        let u_mid = 0.5 * (u0 + u1);
        let mut hits = [Vec3::ZERO; 3];
        let mut count = 0usize;
        for (p, q) in [
            (triangle[0], triangle[1]),
            (triangle[1], triangle[2]),
            (triangle[2], triangle[0]),
        ] {
            let du = q.uv.x - p.uv.x;
            if (p.uv.x - u_mid) * (q.uv.x - u_mid) <= 0.0 && du.abs() > 1e-6 {
                let t = ((u_mid - p.uv.x) / du).clamp(0.0, 1.0);
                hits[count] = p.position.lerp(q.position, t);
                count += 1;
            }
        }
        if count < 2 {
            continue;
        }
        let mut best_pair = (hits[0], hits[1]);
        let mut best_dist_sq = hits[0].xz().distance_squared(hits[1].xz());
        if count == 3 {
            for (a, b) in [(hits[0], hits[2]), (hits[1], hits[2])] {
                let d_sq = a.xz().distance_squared(b.xz());
                if d_sq > best_dist_sq {
                    best_dist_sq = d_sq;
                    best_pair = (a, b);
                }
            }
        }
        if best_dist_sq >= 0.05 * 0.05 {
            road_cables.push(RoadCable {
                a: best_pair.0.xz(),
                b: best_pair.1.xz(),
                y: 0.5 * (best_pair.0.y + best_pair.1.y),
                half_width: START_CABLE_HALF_WIDTH_M,
                height: START_CABLE_HEIGHT_M,
            });
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn load_objects(
    data: &[u8],
    textures: &BTreeMap<&str, &[u8]>,
    scenery: &mut BTreeMap<String, SceneryMaterial>,
    obstacles: &mut Obstacles,
    masks: &mut BTreeMap<String, TextureMask>,
    props: &mut Vec<Prop>,
    road_cables: &mut Vec<RoadCable>,
    backdrops: bool,
) -> Result<usize> {
    let bank = parse_placed_objects(data)?;
    enrich_placed_objects(
        bank,
        textures,
        scenery,
        obstacles,
        masks,
        props,
        road_cables,
        backdrops,
    )
}

#[allow(clippy::too_many_arguments)]
fn enrich_placed_objects(
    bank: ParsedObjectBank,
    textures: &BTreeMap<&str, &[u8]>,
    scenery: &mut BTreeMap<String, SceneryMaterial>,
    obstacles: &mut Obstacles,
    masks: &mut BTreeMap<String, TextureMask>,
    props: &mut Vec<Prop>,
    road_cables: &mut Vec<RoadCable>,
    backdrops: bool,
) -> Result<usize> {
    let names = &bank.texture_names;
    for name in names {
        if name.eq_ignore_ascii_case("invis") {
            continue;
        }
        let bytes = texture_bytes(textures, name)?;
        if !scenery.contains_key(name) {
            scenery.insert(
                name.clone(),
                SceneryMaterial {
                    texture: bytes.to_vec(),
                    cells: BTreeMap::new(),
                },
            );
        }
        if !masks.contains_key(name) {
            masks.insert(name.clone(), TextureMask::load(bytes)?);
        }
    }

    let mut placed = 0;
    for object in bank.objects {
        let cell = object.cell;
        let flags = object.flags;
        let billboard = object.billboard;
        let mut faces: Vec<(&String, [StageVertex; 3])> = object
            .faces
            .into_iter()
            .map(|(mat_idx, triangle)| (&names[mat_idx], triangle))
            .collect();
        let object_has_zero_normals = billboard.is_none()
            && faces.iter().any(|(_, triangle)| {
                triangle
                    .iter()
                    .any(|vertex| vertex.normal.length_squared() < 1e-4)
            });
        let mut trunk_offset = Vec3::ZERO;
        let mut prop = None;
        let points = || faces.iter().flat_map(|(_, triangle)| triangle).copied();
        let mut woody_billboard = false;
        if let Some((anchor, scale)) = billboard
            && let Some((name, _)) = faces
                .iter()
                .find(|(name, _)| name.starts_with("tre_") || is_shrub(name))
        {
            woody_billboard = true;
            if let Some((bottom, top, offset, radius)) =
                billboard_trunk(scale, &masks[*name], points())
            {
                trunk_offset = offset;
                let base = anchor + Vec3::Y * bottom;
                let height = top - bottom;
                if is_shrub(name) {
                    let radius = radius.max(
                        points()
                            .map(|vertex| (vertex.position * scale - offset).xz().length())
                            .fold(0.0, f32::max)
                            * 0.48,
                    );
                    prop = Some(props.len());
                    obstacles.insert_shrub(props.len(), base, height * 0.78, radius);
                    props.push(Prop::shrub(base, height));
                } else {
                    obstacles.insert_trunk(base, height, radius);
                }
            }
        } else if !backdrops
            && billboard.is_none()
            && !faces.is_empty()
            && faces.iter().all(|(name, _)| {
                name.starts_with("tsn_") || name.starts_with("sgn_chv")
            })
        {
            prop = Some(props.len());
            let (min, max) = points().fold(
                (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
                |(min, max), vertex| (min.min(vertex.position), max.max(vertex.position)),
            );
            let foot = ((min + max) * 0.5).with_y(min.y);
            props.push(Prop::folding_sign(foot, max.y - min.y));
        } else if !backdrops
            && billboard.is_none()
            && !faces.is_empty()
            && faces.iter().all(|(name, _)| name.starts_with("rsn_"))
        {
            prop = Some(props.len());
            props.push(Prop::sign(
                faces
                    .iter()
                    .map(|(_, triangle)| triangle.map(|v| v.position)),
            ));
        }
        let mut split = Vec::new();
        let mut pole_foot = None;
        if !backdrops
            && billboard.is_none()
            && let Some(family) = faces.first().and_then(|(name, _)| pole_family(name))
            && faces
                .iter()
                .all(|(name, _)| pole_family(name) == Some(family))
        {
            let profile = pole_profile(family);
            let (pole, sections) = split_pole_with_profile(&faces, profile);
            prop = Some(props.len());
            pole_foot = Some(pole.foot);
            props.push(Prop::utility_pole(pole));
            split = sections;
            faces.clear();
        }
        let draw_faces = split
            .into_iter()
            .chain(faces.into_iter().map(|(material, triangle)| PoleFace {
                material,
                triangle,
                stump: false,
                cap: false,
            }));
        for PoleFace {
            material: name,
            mut triangle,
            stump,
            cap,
        } in draw_faces
        {
            // The source flag distinguishes single sheets from banners with authored faces on
            // both sides. Backdrop strips without paired faces also need a visible reverse.
            let double_sided = flags & 1 != 0
                || (backdrops && !name.starts_with("ban_"))
                || (woody_billboard && prop.is_some());
            let batch = scenery
                .get_mut(name)
                .ok_or("Matériau du décor absent")?
                .cells
                .entry((cell.x, cell.y, double_sided))
                .or_default();
            let mask = &masks[name];
            if name.starts_with("tresh") {
                forest_trunks(name, mask, triangle, obstacles);
            } else if is_start_cable(name) {
                if !backdrops && billboard.is_none() {
                    extract_road_cables(mask, triangle, road_cables);
                }
            } else if !woody_billboard && !cap {
                let (_, scale) = billboard.unwrap_or((Vec3::ZERO, Vec3::ONE));
                let textured = triangle.map(|vertex| TexturedVertex {
                    position: vertex.position * scale,
                    uv: vertex.uv,
                });
                let insert = |face| {
                    if let Some(prop) = prop {
                        if let Some(foot) = pole_foot {
                            obstacles.insert_pole(prop, face, foot, stump);
                        } else {
                            obstacles.insert_prop(prop, face);
                        }
                    } else if backdrops && is_shrub(name) {
                        obstacles.insert_brush(face);
                    } else {
                        obstacles.insert(face, billboard.map(|(anchor, _)| anchor));
                    }
                };
                if (prop.is_none() && billboard.is_none() && is_continuous_barrier(name, backdrops))
                    || (backdrops
                        && (is_shrub(name)
                            || name.starts_with("tre_")
                            || name.starts_with("tsh_")))
                    || pole_foot.is_some()
                {
                    mask.clip_bounds(textured, insert);
                } else {
                    mask.clip(textured, insert);
                }
            }
            if billboard.is_none() {
                // Paired back-to-back sponsor banners (`ban_*` in `temp.sht`) have their
                // authored vertex normals destroyed by opposite-face averaging: ~98% cancel to
                // Vec3::ZERO (rendered unlit/backlit) and the remaining ~2% retain normalized
                // floating-point noise like (±1, 0, 0). Use the exact geometric face normal on
                // every triangle of such paired banner objects, and repair any zero normal on
                // all other non-billboard geometry.
                let force_face = backdrops && object_has_zero_normals && name.starts_with("ban_");
                repair_triangle_normals(&mut triangle, force_face);
            }
            for mut vertex in triangle {
                let billboard_offset = billboard.map(|(anchor, scale)| {
                    let offset = vertex.position * scale - trunk_offset;
                    vertex.position = anchor;
                    offset
                });
                batch.push(SceneryVertex {
                    vertex,
                    billboard_offset,
                    prop,
                    pole_stump: stump,
                });
            }
        }
        placed += 1;
    }
    Ok(placed)
}

fn billboard_trunk(
    scale: Vec3,
    mask: &TextureMask,
    vertices: impl Iterator<Item = StageVertex> + Clone,
) -> Option<(f32, f32, Vec3, f32)> {
    let bottom = vertices
        .clone()
        .map(|vertex| vertex.position.y)
        .fold(f32::INFINITY, f32::min);
    let top = vertices
        .clone()
        .map(|vertex| vertex.position.y)
        .fold(f32::NEG_INFINITY, f32::max);
    let mut base = vertices.filter(|vertex| vertex.position.y < bottom + 0.01);
    let first = base.next()?;
    let (left, right) = base.fold((first, first), |(left, right), vertex| {
        (
            if vertex.uv.x < left.uv.x {
                vertex
            } else {
                left
            },
            if vertex.uv.x > right.uv.x {
                vertex
            } else {
                right
            },
        )
    });
    let width = right.uv.x - left.uv.x;
    if width <= 0.0 {
        return None;
    }
    let run = mask
        .trunk_runs(left.uv.y.max(right.uv.y), vec2(left.uv.x, right.uv.x))
        .into_iter()
        .filter(|run| mask.u(run.end) > left.uv.x && mask.u(run.start) < right.uv.x)
        .max_by_key(|run| run.end - run.start)?;
    let a = left.position.lerp(
        right.position,
        ((mask.u(run.start) - left.uv.x) / width).clamp(0.0, 1.0),
    );
    let b = left.position.lerp(
        right.position,
        ((mask.u(run.end) - left.uv.x) / width).clamp(0.0, 1.0),
    );
    let radius = ((b - a) * scale).xz().length() * 0.5;
    // Use the trunk's center as the visual pivot as well as the collision center.
    let offset = ((a + b) * 0.5 * scale).with_y(0.0);
    Some((bottom * scale.y, top * scale.y, offset, radius))
}

fn parse_horizon_palette(data: &[u8]) -> Option<HorizonPalette> {
    if data.len() < 0x48 {
        return None;
    }
    Some(HorizonPalette {
        zenith: [data[0x1c], data[0x1d], data[0x1e]],
        horizon: [data[0x20], data[0x21], data[0x22]],
        sun: [data[0x24], data[0x25], data[0x26], data[0x27]],
        haze: [data[0x28], data[0x29], data[0x2a]],
        sun_tint: [data[0x38], data[0x39], data[0x3a]],
        fog_tint: [data[0x44], data[0x45], data[0x46]],
    })
}

fn load_horizon_palettes(entries: &BTreeMap<&str, &[u8]>) -> HorizonPalettes {
    let time = std::env::var("CMR2_SKY_TIME")
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "1200".to_owned());
    let find = |suffix: &str| -> Option<HorizonPalette> {
        let wanted = format!("{time}{suffix}.hor");
        let fallback = format!("1200{suffix}.hor");
        entries
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case(&wanted))
            .or_else(|| {
                entries
                    .iter()
                    .find(|(name, _)| name.eq_ignore_ascii_case(&fallback))
            })
            .and_then(|(_, data)| parse_horizon_palette(data))
    };
    let defaults = HorizonPalettes::default();
    HorizonPalettes {
        clear: find("").unwrap_or(defaults.clear),
        cloudy: find("clo").unwrap_or(defaults.cloudy),
        storm: find("sto").unwrap_or(defaults.storm),
        blizzard: find("bli").unwrap_or(defaults.blizzard),
    }
}

fn load_horizon_meshes(
    data: &[u8],
    textures: &BTreeMap<&str, &[u8]>,
) -> Result<Vec<HorizonMaterial>> {
    if field::<4>(data, 0)? != *b"PP_F" {
        return Err("En-tête PP_F attendu dans temp.gro".into());
    }
    let n_nodes = usize::from(u16_at(data, 0x18)?);
    let n_meshes = usize::from(u16_at(data, 0x1a)?);
    let meshes_start = HEADER_SIZE + n_nodes * NODE_SIZE;
    let meshes = records(data, meshes_start, n_meshes, MESH_SIZE)?;
    let geometry = MeshData::load(data, meshes_start + meshes.len())?;
    let names = texture_names(data)?;
    let mut materials = names
        .iter()
        .map(|name| {
            Ok(HorizonMaterial {
                texture: texture_bytes(textures, name)?.to_vec(),
                vertices: Vec::new(),
            })
        })
        .collect::<Result<Vec<_>>>()?;
    for mesh in meshes.chunks_exact(MESH_SIZE) {
        let (local_triangles, local_vertices) = geometry.mesh(mesh)?;
        for face in local_triangles.chunks_exact(TRIANGLE_SIZE) {
            let mat_idx = u32_at(face, 4)? as usize;
            if names
                .get(mat_idx)
                .is_some_and(|name| name.eq_ignore_ascii_case("invis"))
            {
                continue;
            }
            let material = materials
                .get_mut(mat_idx)
                .ok_or("Indice de texture d’horizon hors limites")?;
            let mut triangle = read_triangle(face, local_vertices)?;
            reflect_triangle(&mut triangle);
            for vertex in &mut triangle {
                vertex.position = vec3(
                    vertex.position.x * SKY_SCALE,
                    (vertex.position.y - SKY_HORIZON_Y) * SKY_SCALE,
                    vertex.position.z * SKY_SCALE,
                );
                vertex.normal = Vec3::ZERO;
            }
            material.vertices.extend(triangle);
        }
    }
    materials.retain(|mat| !mat.vertices.is_empty());
    Ok(materials)
}

fn texture_bytes<'a>(textures: &BTreeMap<&str, &'a [u8]>, name: &str) -> Result<&'a [u8]> {
    let filename = format!("{name}.dds");
    textures
        .get(filename.as_str())
        .copied()
        .ok_or_else(|| format!("Texture absente de la banque de la spéciale : {filename}").into())
}

fn reflect_triangle(triangle: &mut [StageVertex; 3]) {
    for vertex in triangle {
        vertex.position = track_to_world(vertex.position);
        vertex.normal = track_to_world(vertex.normal);
    }
}

fn repair_triangle_normals(triangle: &mut [StageVertex; 3], force_face_normal: bool) {
    let needs_repair = force_face_normal
        || triangle
            .iter()
            .any(|vertex| vertex.normal.length_squared() < 1e-4);
    if !needs_repair {
        return;
    }
    let face_normal = (triangle[1].position - triangle[0].position)
        .cross(triangle[2].position - triangle[0].position)
        .normalize_or_zero();
    let fallback = if face_normal.length_squared() > 1e-6 {
        face_normal
    } else {
        Vec3::Y
    };
    for vertex in triangle {
        if force_face_normal || vertex.normal.length_squared() < 1e-4 {
            vertex.normal = fallback;
        }
    }
}

fn read_triangle(face: &[u8], vertices: &[u8]) -> Result<[StageVertex; 3]> {
    let vertex = |offset| {
        let index = usize::from(u16_at(face, offset)?);
        read_vertex(records(vertices, index * VERTEX_SIZE, 1, VERTEX_SIZE)?)
    };
    Ok([vertex(0x40)?, vertex(0x44)?, vertex(0x42)?])
}

fn read_vertex(vertex: &[u8]) -> Result<StageVertex> {
    let read = |offset| Ok::<_, std::io::Error>(f32::from_le_bytes(field(vertex, offset)?));
    let position = vec3(read(0)?, read(4)?, read(8)?);
    let normal = vec3(read(12)?, read(16)?, read(20)?);
    let uv = vec2(read(0x20)?, read(0x24)?);
    if !position.is_finite() || !normal.is_finite() || !uv.is_finite() {
        return Err("Sommet de la spéciale invalide".into());
    }
    Ok(StageVertex {
        position,
        normal,
        uv,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn installed_game() -> PathBuf {
        std::env::var_os("CMR2_GAME").map_or_else(
            || {
                PathBuf::from(
                    std::env::var_os("ProgramFiles(x86)")
                        .unwrap_or_else(|| "C:\\Program Files (x86)".into()),
                )
                .join("Codemasters/Colin McRae Rally 2")
            },
            PathBuf::from,
        )
    }

    #[test]
    fn parse_placed_objects_reads_minimal_ppf_and_reflects_non_billboards() -> Result<()> {
        let obj_count = 2usize; // 1 active non-billboard, 1 inactive (0x14 == 0)
        let tri_count = 1usize;
        let vert_count = 3usize;
        let meshes_start = HEADER_SIZE;
        let objects_start = meshes_start + obj_count * MESH_SIZE;
        let tris_start = objects_start + obj_count * OBJECT_SIZE;
        let verts_start = tris_start + tri_count * TRIANGLE_SIZE;
        let mats_start = verts_start + vert_count * VERTEX_SIZE;
        let names_start = mats_start + 24; // 16-byte header + 1 layer (8 bytes)
        let total_len = names_start + 0x104;
        let mut buf = vec![0u8; total_len];
        buf[0..4].copy_from_slice(b"PP_F");
        buf[8..12].copy_from_slice(&(mats_start as u32).to_le_bytes());
        buf[12..16].copy_from_slice(&(names_start as u32).to_le_bytes());
        buf[0x14..0x18].copy_from_slice(&(vert_count as u32).to_le_bytes());
        buf[0x1c..0x1e].copy_from_slice(&(obj_count as u16).to_le_bytes());
        buf[0x20..0x24].copy_from_slice(&(tri_count as u32).to_le_bytes());
        buf[0x24..0x26].copy_from_slice(&1u16.to_le_bytes());

        // Mesh 0: 1 LOD, 3 verts at 0, 1 tri at 0, flags = 0 (non-billboard).
        buf[meshes_start + 0x10..meshes_start + 0x14].copy_from_slice(&3u32.to_le_bytes());
        buf[meshes_start + 0x28..meshes_start + 0x2c].copy_from_slice(&1u32.to_le_bytes());
        buf[meshes_start + 0x113] = 1;

        // Object 0: active (0x14 = 1), mesh_offset = 0, position = (10, 0, 20) in fixed 16.16.
        buf[objects_start..objects_start + 4].copy_from_slice(&(10i32 * 65536).to_le_bytes());
        buf[objects_start + 8..objects_start + 12].copy_from_slice(&(20i32 * 65536).to_le_bytes());
        buf[objects_start + 0x14] = 1;
        // Object 1: inactive (0x14 = 0).

        // Triangle 0: mat 0, indices 0, 1, 2.
        buf[tris_start + 0x40..tris_start + 0x42].copy_from_slice(&0u16.to_le_bytes());
        buf[tris_start + 0x42..tris_start + 0x44].copy_from_slice(&1u16.to_le_bytes());
        buf[tris_start + 0x44..tris_start + 0x46].copy_from_slice(&2u16.to_le_bytes());

        // Vertex 0: position (2.0, 3.0, 4.0), normal (1.0, 0.0, 0.0).
        let write_vert = |buf: &mut [u8], idx: usize, p: [f32; 3], n: [f32; 3]| {
            let base = verts_start + idx * VERTEX_SIZE;
            for (k, v) in p.into_iter().enumerate() {
                buf[base + k * 4..base + k * 4 + 4].copy_from_slice(&v.to_le_bytes());
            }
            for (k, v) in n.into_iter().enumerate() {
                buf[base + 12 + k * 4..base + 12 + k * 4 + 4].copy_from_slice(&v.to_le_bytes());
            }
        };
        write_vert(&mut buf, 0, [2.0, 3.0, 4.0], [1.0, 0.0, 0.0]);
        write_vert(&mut buf, 1, [3.0, 3.0, 4.0], [1.0, 0.0, 0.0]);
        write_vert(&mut buf, 2, [2.0, 4.0, 4.0], [1.0, 0.0, 0.0]);

        // Material 0: 1 layer, name index 0.
        buf[mats_start + 12..mats_start + 14].copy_from_slice(&1u16.to_le_bytes());
        buf[names_start..names_start + 10].copy_from_slice(b"fen_01.dds");

        let bank = parse_placed_objects(&buf)?;
        assert_eq!(bank.texture_names, vec!["fen_01"]);
        assert_eq!(bank.objects.len(), 1);
        assert!(bank.objects[0].billboard.is_none());
        assert_eq!(bank.objects[0].faces.len(), 1);
        // X is reflected for non-billboards.
        assert_eq!(bank.objects[0].faces[0].1[0].position, vec3(-2.0, 3.0, 4.0));
        assert_eq!(bank.objects[0].faces[0].1[0].normal, vec3(-1.0, 0.0, 0.0));
        Ok(())
    }

    #[test]
    fn repair_triangle_normals_replaces_zero_and_preserves_valid() {
        // Non-degenerate CCW triangle in XY plane: (b - a) x (c - a) = +Z.
        let mut tri = [
            StageVertex {
                position: vec3(0.0, 0.0, 0.0),
                normal: Vec3::ZERO,
                uv: Vec2::ZERO,
            },
            StageVertex {
                position: vec3(1.0, 0.0, 0.0),
                normal: Vec3::ZERO,
                uv: Vec2::ZERO,
            },
            StageVertex {
                position: vec3(0.0, 1.0, 0.0),
                normal: Vec3::ZERO,
                uv: Vec2::ZERO,
            },
        ];
        repair_triangle_normals(&mut tri, false);
        for v in &tri {
            assert!(
                v.normal.abs_diff_eq(Vec3::Z, 1e-5),
                "expected +Z face normal, got {:?}",
                v.normal
            );
        }

        // Valid non-zero normals are preserved when force_face_normal == false.
        let custom = vec3(0.2, 0.3, 0.93).normalize();
        tri[0].normal = custom;
        tri[1].normal = Vec3::ZERO;
        tri[2].normal = custom;
        repair_triangle_normals(&mut tri, false);
        assert!(tri[0].normal.abs_diff_eq(custom, 1e-5));
        assert!(tri[1].normal.abs_diff_eq(Vec3::Z, 1e-5));
        assert!(tri[2].normal.abs_diff_eq(custom, 1e-5));

        // Spurious cancellation noise (e.g. -X on a Z-facing triangle) is replaced when forced.
        tri[0].normal = Vec3::NEG_X;
        tri[1].normal = Vec3::NEG_X;
        tri[2].normal = Vec3::NEG_X;
        repair_triangle_normals(&mut tri, true);
        for v in &tri {
            assert!(
                v.normal.abs_diff_eq(Vec3::Z, 1e-5),
                "expected forced +Z face normal, got {:?}",
                v.normal
            );
        }

        // Degenerate zero-area triangle with zero normals falls back safely to Vec3::Y.
        let mut deg = [
            StageVertex {
                position: vec3(1.0, 2.0, 3.0),
                normal: Vec3::ZERO,
                uv: Vec2::ZERO,
            },
            StageVertex {
                position: vec3(1.0, 2.0, 3.0),
                normal: Vec3::ZERO,
                uv: Vec2::ZERO,
            },
            StageVertex {
                position: vec3(1.0, 2.0, 3.0),
                normal: Vec3::ZERO,
                uv: Vec2::ZERO,
            },
        ];
        repair_triangle_normals(&mut deg, false);
        for v in &deg {
            assert!(v.normal.is_finite());
            assert!(v.normal.abs_diff_eq(Vec3::Y, 1e-5));
        }
    }

    #[test]
    fn parse_horizon_palette_extracts_cmr2_colors() {
        assert!(parse_horizon_palette(&[0u8; 32]).is_none());
        let mut raw = [0u8; 80];
        raw[0x1c..0x1f].copy_from_slice(&[33, 134, 255]);
        raw[0x20..0x23].copy_from_slice(&[195, 235, 255]);
        raw[0x24..0x28].copy_from_slice(&[255, 245, 245, 255]);
        raw[0x28..0x2b].copy_from_slice(&[144, 163, 166]);
        raw[0x38..0x3b].copy_from_slice(&[255, 255, 245]);
        raw[0x44..0x47].copy_from_slice(&[130, 130, 140]);
        let parsed = parse_horizon_palette(&raw).expect("valid 80-byte palette");
        assert_eq!(parsed.zenith, [33, 134, 255]);
        assert_eq!(parsed.horizon, [195, 235, 255]);
        assert_eq!(parsed.sun, [255, 245, 245, 255]);
        assert_eq!(parsed.haze, [144, 163, 166]);
        assert_eq!(parsed.sun_tint, [255, 255, 245]);
        assert_eq!(parsed.fog_tint, [130, 130, 140]);
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn finland_1_and_france_1_load_real_sky_and_horizon() -> Result<()> {
        let game = installed_game();
        for (stage_rel, tex_rel) in [
            ("Game/Tracks/Finland/fin01hi.bfl", "Game/Tracks/Finland/finhit.bfl"),
            ("Game/Tracks/France/fra01hi.bfl", "Game/Tracks/France/frahit.bfl"),
        ] {
            let stage_bytes = crate::decode(&game.join(stage_rel))?;
            let tex_bytes = crate::decode(&game.join(tex_rel))?;
            let entries = crate::archive(&stage_bytes)?;
            let textures = crate::archive(&tex_bytes)?;
            let (model, _) = StageModel::load(&entries, &textures)?;
            let sky = model.sky.expect("StageSky should be loaded from temp.gro");
            assert_eq!(sky.horizon_meshes.len(), 2, "{stage_rel}: expected 2 horizon materials");
            let total_verts: usize = sky.horizon_meshes.iter().map(|m| m.vertices.len()).sum();
            assert_eq!(total_verts, 72, "{stage_rel}: expected 24 triangles (72 verts)");
            assert!(sky.sun_texture.is_some(), "{stage_rel}: expected sun_004.dds");
            assert!(
                sky.palettes.clear.zenith[2] > sky.palettes.clear.zenith[0]
                    && sky.palettes.clear.zenith[2] > 200,
                "{stage_rel}: expected clear blue zenith, got {:?}",
                sky.palettes.clear.zenith
            );
        }
        Ok(())
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn finland_1_stage_model_has_no_zero_normals() -> Result<()> {
        let game = installed_game();
        let stage_bytes = crate::decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
        let tex_bytes = crate::decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
        let entries = crate::archive(&stage_bytes)?;
        let textures = crate::archive(&tex_bytes)?;
        let (model, _) = StageModel::load(&entries, &textures)?;

        for mat in &model.ground {
            for v in &mat.vertices {
                assert!(
                    v.normal.is_finite() && v.normal.length_squared() > 0.9,
                    "ground vertex has degenerate normal: {:?}",
                    v.normal
                );
            }
        }
        for mat in &model.scenery {
            for verts in mat.cells.values() {
                for sv in verts {
                    if sv.billboard_offset.is_none() {
                        assert!(
                            sv.vertex.normal.is_finite() && sv.vertex.normal.length_squared() > 0.9,
                            "non-billboard scenery vertex has degenerate normal: {:?}",
                            sv.vertex.normal
                        );
                    }
                }
            }
        }
        Ok(())
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn start_gantry_countdown_lights_face_approaching_car() -> Result<()> {
        let game = installed_game();
        for (stage_rel, tex_rel, start_fwd) in [
            (
                "Game/Tracks/Finland/fin01hi.bfl",
                "Game/Tracks/Finland/finhit.bfl",
                vec3(0.780, 0.0, 0.626),
            ),
            (
                "Game/Tracks/Finland/fin02hi.bfl",
                "Game/Tracks/Finland/finhit.bfl",
                vec3(-0.625, 0.0, 0.780),
            ),
        ] {
            let stage_bytes = crate::decode(&game.join(stage_rel))?;
            let tex_bytes = crate::decode(&game.join(tex_rel))?;
            let entries = crate::archive(&stage_bytes)?;
            let textures = crate::archive(&tex_bytes)?;
            let (model, _) = StageModel::load(&entries, &textures)?;
            let lgt_bytes = textures["lgt_au1b.dds"];
            let lgt_mat = model
                .scenery
                .iter()
                .find(|m| m.texture.as_slice() == lgt_bytes)
                .expect("lgt_au1b material present");
            let mut led_tris = 0usize;
            for verts in lgt_mat.cells.values() {
                for tri in verts.chunks_exact(3) {
                    let [a, b, c] = [tri[0].vertex, tri[1].vertex, tri[2].vertex];
                    let fn_vec = (b.position - a.position)
                        .cross(c.position - a.position)
                        .normalize_or_zero();
                    assert!(
                        fn_vec.dot(a.normal) > 0.5,
                        "{stage_rel}: lgt_au1b winding flipped vs authored normal"
                    );
                    if a.uv.y.max(b.uv.y).max(c.uv.y) <= 0.51 {
                        led_tris += 1;
                        assert!(
                            fn_vec.dot(start_fwd) < -0.5,
                            "{stage_rel}: LED face must point toward approaching car, got fn={fn_vec:?}"
                        );
                    }
                }
            }
            assert_eq!(led_tris, 2, "{stage_rel}: expected 2 LED triangles");
        }
        Ok(())
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn greece_1_bushes_are_soft_brush_and_obstacle_count_is_bounded() -> Result<()> {
        let game = installed_game();
        let stage_bytes = crate::decode(&game.join("Game/Tracks/Greece/gre01hi.bfl"))?;
        let tex_bytes = crate::decode(&game.join("Game/Tracks/Greece/grehit.bfl"))?;
        let entries = crate::archive(&stage_bytes)?;
        let textures = crate::archive(&tex_bytes)?;
        let (_, obstacles) = StageModel::load(&entries, &textures)?;
        let total = obstacles.face_count();
        let brush = obstacles.brush_face_count();
        eprintln!("Grèce 1 obstacles : total={total}, brush={brush}");
        assert!(
            total < 120_000,
            "Grèce 1 a trop de faces d'obstacles ({total}), régression TextureMask ?"
        );
        assert!(
            brush > 1_000,
            "les buissons bsh_sh1* de Grèce 1 doivent être dans brush_cells ({brush})"
        );
        Ok(())
    }
}
