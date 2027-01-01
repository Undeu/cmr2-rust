mod classify;

use glam::*;
use std::collections::BTreeMap;

use self::classify::{
    classify_placed_prop, forest_trunks, is_continuous_barrier, is_folding_sign, is_shrub,
    is_start_cable, pole_family, pole_profile,
};
pub(in crate::drive) use self::classify::{DynamicPropSpec, PropAnchorMode, PropMaterial};
use super::{
    obstacles::Obstacles,
    poles::{PoleFace, split_pole_with_profile},
    props::Prop,
    terrain::{
        ASPHALT, GRASS_VERGE_A, GRAVEL_ROAD_A, ROCK, RoadCable, SNOW_FIELD, SOIL_SHOULDER_A,
        Terrain,
    },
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
const COPLANAR_GROUND_SHEET_TOLERANCE_M: f32 = 0.12;
const UNDER_DECK_WALL_ABOVE_TOLERANCE_M: f32 = 0.12;
const UNDER_DECK_WALL_CLEARANCE_M: f32 = 0.25;
const UNDER_DECK_WALL_SIDE_PROBE_M: f32 = 0.35;
const UNDER_DECK_WALL_CURB_MAX_DROP_M: f32 = 0.80;
const UNDER_DECK_WALL_CURB_MIN_DROP_M: f32 = 0.15;
const UNDER_DECK_WALL_DECK_BAND_M: f32 = 0.18;
const UNCOVERED_TERRAIN_SLOPE_MAX_NORMAL_Y: f32 = 0.85;
const UNCOVERED_TERRAIN_HPC_TOLERANCE_M: f32 = 1.5;
const UNCOVERED_DRIVABLE_VERTEX_TOLERANCE_M: f32 = 0.50;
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
    pub cloth_banners: Vec<crate::drive::cloth::ClothBannerSpec>,
    pub props: Vec<Prop>,
    pub road_cables: Vec<RoadCable>,
    pub sky: Option<StageSky>,
}

pub(super) struct GroundMaterial {
    pub name: String,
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
    pub name: String,
    pub texture: Vec<u8>,
    pub retroreflectivity: f32,
    pub cells: BTreeMap<(i32, i32, bool), Vec<SceneryVertex>>,
}

pub(super) fn scenery_retroreflectivity(name: &str) -> f32 {
    if name == "sgn_chva" || name == "rsn_st1b" {
        // Metallic backplate/posts of chevrons and wooden/metal support frames of sector signs.
        0.0
    } else if name.starts_with("sgn_chv") {
        // Large Finnish/rally chevron boards: Type XI / Diamond Grade micro-prismatic sheeting.
        1.0
    } else if name.starts_with("tsn_") || name.starts_with("sgn_") {
        // Warning & turn signs: high-intensity micro-prismatic sheeting.
        0.85
    } else if name.starts_with("rsn_") {
        // Rally sector / timing boards: Engineer Grade glass-bead sheeting.
        0.55
    } else if name.starts_with("pst_")
        || name.starts_with("bol_")
        || name.starts_with("mrk_")
        || name.starts_with("del_")
    {
        // Roadside delineators & bollards: point/strip reflectors.
        0.35
    } else {
        0.0
    }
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
        Self::load_with_terrain(entries, textures, None)
    }

    pub fn load_with_terrain(
        entries: &BTreeMap<&str, &[u8]>,
        textures: &BTreeMap<&str, &[u8]>,
        terrain: Option<&Terrain>,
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
                    let textured = [0, 1, 2].map(|i| TexturedVertex {
                        position: tri[i].position,
                        uv: tri[i].uv,
                    });
                    if let Some(y_cap) =
                        terrain.and_then(|t| under_deck_wall_y_cap([a, b, c], normal, t))
                    {
                        let min_y = a.y.min(b.y).min(c.y);
                        if y_cap - min_y < TERRAIN_WALL_MIN_HEIGHT_M {
                            continue;
                        }
                        let mask = match &mut mask {
                            Some(mask) => mask,
                            None => mask.insert(TextureMask::load(&material.texture)?),
                        };
                        for sub_tri in clip_triangle_below_y(textured, y_cap) {
                            mask.clip(sub_tri, |face| obstacles.insert(face, None));
                        }
                    } else {
                        let mask = match &mut mask {
                            Some(mask) => mask,
                            None => mask.insert(TextureMask::load(&material.texture)?),
                        };
                        mask.clip(textured, |face| obstacles.insert(face, None));
                    }
                }
            }
        }
        let mut masks = BTreeMap::new();
        let mut props = Vec::new();
        let mut road_cables = Vec::new();
        let mut cloth_banners = Vec::new();
        for (name, backdrops) in [("temp.obj", false), ("temp.sht", true)] {
            let count = load_objects(
                entry(name)?,
                textures,
                &mut scenery,
                &mut obstacles,
                &mut masks,
                &mut props,
                &mut road_cables,
                &mut cloth_banners,
                backdrops,
                terrain,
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
            cloth_banners,
            props,
            road_cables,
            sky,
        };
        Ok((model, obstacles))
    }

    pub fn add_uncovered_terrain_slopes(
        &self,
        terrain: &Terrain,
        obstacles: &mut Obstacles,
    ) -> Result<usize> {
        let mut added = 0usize;
        for material in &self.ground {
            let mut mask: Option<TextureMask> = None;
            for tri in material.vertices.chunks_exact(3) {
                let [a, b, c] = [tri[0].position, tri[1].position, tri[2].position];
                let normal = (b - a).cross(c - a);
                let len_sq = normal.length_squared();
                let dy = a.y.max(b.y).max(c.y) - a.y.min(b.y).min(c.y);
                if len_sq <= 1e-8 || dy < TERRAIN_WALL_MIN_HEIGHT_M {
                    continue;
                }
                let abs_ny = (normal.y / len_sq.sqrt()).abs();
                if !(TERRAIN_WALL_MAX_NORMAL_Y..UNCOVERED_TERRAIN_SLOPE_MAX_NORMAL_Y)
                    .contains(&abs_ny)
                {
                    continue;
                }
                let centroid = (a + b + c) / 3.0;
                let covered_by_hpc = terrain
                    .ground(centroid.xz(), centroid.y)
                    .is_some_and(|g| (g.height - centroid.y).abs() < UNCOVERED_TERRAIN_HPC_TOLERANCE_M);
                if covered_by_hpc {
                    continue;
                }
                let mask = match &mut mask {
                    Some(mask) => mask,
                    None => mask.insert(TextureMask::load(&material.texture)?),
                };
                let textured = [0, 1, 2].map(|i| TexturedVertex {
                    position: tri[i].position,
                    uv: tri[i].uv,
                });
                mask.clip(textured, |face| {
                    obstacles.insert(face, None);
                    added += 1;
                });
            }
        }
        Ok(added)
    }

    pub fn add_uncovered_drivable_ground(&self, terrain: &mut Terrain) -> usize {
        let mut pending = Vec::new();
        for material in &self.ground {
            let surface = inferred_ground_surface(&material.name);
            for tri in material.vertices.chunks_exact(3) {
                let [a, b, c] = [tri[0].position, tri[1].position, tri[2].position];
                let normal = (b - a).cross(c - a);
                let len_sq = normal.length_squared();
                let area_xz = (b - a).xz().perp_dot((c - a).xz()).abs();
                if len_sq <= 1e-8 || area_xz < 0.001 {
                    continue;
                }
                let abs_ny = (normal.y / len_sq.sqrt()).abs();
                if abs_ny < UNCOVERED_TERRAIN_SLOPE_MAX_NORMAL_Y {
                    continue;
                }
                let centroid = (a + b + c) / 3.0;
                if terrain.heights_at(centroid.xz()).is_empty() {
                    pending.push(([a, b, c], surface));
                }
            }
        }
        let mut added = 0usize;
        for _ in 0..2 {
            let mut to_add = Vec::new();
            let mut remaining = Vec::with_capacity(pending.len());
            for (tri, surface) in pending {
                let centroid = (tri[0] + tri[1] + tri[2]) / 3.0;
                if !terrain.heights_at(centroid.xz()).is_empty() {
                    continue;
                }
                let attached = tri.iter().any(|&v| {
                    terrain
                        .ground(v.xz(), v.y)
                        .is_some_and(|g| (g.height - v.y).abs() < UNCOVERED_DRIVABLE_VERTEX_TOLERANCE_M)
                });
                if attached {
                    to_add.push((tri, surface));
                } else {
                    remaining.push((tri, surface));
                }
            }
            if to_add.is_empty() {
                break;
            }
            added += to_add.len();
            for (tri, surface) in to_add {
                terrain.add_face(tri, surface);
            }
            pending = remaining;
        }
        added
    }
}

fn inferred_ground_surface(name: &str) -> u16 {
    let lower = name.to_ascii_lowercase();
    if lower.starts_with("gr") || lower.contains("grass") {
        GRASS_VERGE_A
    } else if lower.starts_with("sn") || lower.starts_with("sw") || lower.contains("snow") {
        SNOW_FIELD
    } else if lower.starts_with("t_")
        || lower.starts_with("t3")
        || lower.starts_with("tl")
        || lower.starts_with("tc")
        || lower.starts_with("tj")
    {
        ASPHALT
    } else if lower.starts_with("g_")
        || lower.starts_with("gm_")
        || lower.starts_with("dt_")
        || lower.starts_with("rd_")
    {
        GRAVEL_ROAD_A
    } else if lower.starts_with("rk") || lower.starts_with("rck") || lower.starts_with("st") {
        ROCK
    } else {
        SOIL_SHOULDER_A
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
                name: name.clone(),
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

fn cap_missing_bottom_faces<'a>(faces: &mut Vec<(&'a String, [StageVertex; 3])>) {
    let mut has_bottom = false;
    let mut has_top = false;
    let mut min_y = f32::INFINITY;
    let mut top_y_sum = 0.0_f32;
    let mut top_v_count = 0usize;
    let mut all_verts: Vec<StageVertex> = Vec::with_capacity(faces.len() * 3);

    for (_, tri) in faces.iter() {
        let fn_ = (tri[1].position - tri[0].position)
            .cross(tri[2].position - tri[0].position)
            .normalize_or_zero();
        if fn_.y < -0.7 {
            has_bottom = true;
            break;
        }
        if fn_.y > 0.7 {
            has_top = true;
            for v in tri {
                top_y_sum += v.position.y;
                top_v_count += 1;
            }
        }
        for v in tri {
            min_y = min_y.min(v.position.y);
            all_verts.push(*v);
        }
    }
    if has_bottom || !has_top || top_v_count == 0 {
        return;
    }

    let fallback_drop = ((top_y_sum / top_v_count as f32) - min_y).max(0.05);
    let mut caps = Vec::new();
    for &(mat_name, tri) in faces.iter() {
        let fn_ = (tri[1].position - tri[0].position)
            .cross(tri[2].position - tri[0].position)
            .normalize_or_zero();
        if fn_.y <= 0.7 {
            continue;
        }
        let bot_normal = -fn_;
        let map_bottom = |v: StageVertex| -> StageVertex {
            let mut best_pos = v.position - Vec3::Y * fallback_drop;
            let mut best_y = f32::INFINITY;
            for cand in &all_verts {
                let dx = cand.position.x - v.position.x;
                let dz = cand.position.z - v.position.z;
                if dx * dx + dz * dz < 0.08 * 0.08
                    && cand.position.y < v.position.y - 0.05
                    && cand.position.y < best_y
                {
                    best_y = cand.position.y;
                    best_pos = cand.position;
                }
            }
            StageVertex {
                position: best_pos,
                normal: bot_normal,
                uv: v.uv,
            }
        };
        let b0 = map_bottom(tri[0]);
        let b1 = map_bottom(tri[1]);
        let b2 = map_bottom(tri[2]);
        // Flip winding so geometric normal points outward (-Y).
        caps.push((mat_name, [b0, b2, b1]));
    }
    faces.extend(caps);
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
    cloth_banners: &mut Vec<crate::drive::cloth::ClothBannerSpec>,
    backdrops: bool,
    terrain: Option<&Terrain>,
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
        cloth_banners,
        backdrops,
        terrain,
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
    cloth_banners: &mut Vec<crate::drive::cloth::ClothBannerSpec>,
    backdrops: bool,
    terrain: Option<&Terrain>,
) -> Result<usize> {
    let cloth_enabled = std::env::var("CMR2_CLOTH").as_deref() != Ok("0");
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
                    name: name.clone(),
                    texture: bytes.to_vec(),
                    retroreflectivity: scenery_retroreflectivity(name),
                    cells: BTreeMap::new(),
                },
            );
        }
        if !masks.contains_key(name) {
            masks.insert(name.clone(), TextureMask::load(bytes)?);
        }
    }

    let mut placed = 0;
    let mut prop_tex_colors: BTreeMap<&str, Option<crate::gfx::Color>> = BTreeMap::new();
    let mut pending_ban_faces: Vec<(usize, String, Vec<u8>, [StageVertex; 3])> = Vec::new();
    let mut pending_ban_meta: Vec<(IVec2, bool, bool, Option<usize>, bool, String, [StageVertex; 3])> =
        Vec::new();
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
        // CMR2 PC stores some placed/rotated objects (e.g. `rsn_*` yellow sector signs) with
        // unrotated canonical vertex normals ((±1,0,0), (0,0,±1)) that disagree with the rotated
        // geometric face normals, causing dark/unlit front faces and inconsistent retroreflection.
        let object_has_misaligned_normals = billboard.is_none()
            && faces.iter().any(|(_, triangle)| {
                let face_normal = (triangle[1].position - triangle[0].position)
                    .cross(triangle[2].position - triangle[0].position)
                    .normalize_or_zero();
                face_normal.length_squared() > 1e-6
                    && triangle.iter().any(|vertex| {
                        vertex.normal.length_squared() >= 1e-4
                            && vertex.normal.normalize().dot(face_normal) < 0.5
                    })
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
            && faces.iter().all(|(name, _)| is_folding_sign(name))
        {
            let (min, max) = points().fold(
                (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
                |(min, max), vertex| (min.min(vertex.position), max.max(vertex.position)),
            );
            let size = max - min;
            if size.y <= 5.0 && size.x.max(size.z) <= 3.5 {
                prop = Some(props.len());
                let foot = ((min + max) * 0.5).with_y(min.y);
                props.push(Prop::folding_sign(foot, size.y));
            }
        } else if !backdrops
            && billboard.is_none()
            && let Some(mut spec) = classify_placed_prop(&faces)
        {
            let mut sum = [0.0_f32; 3];
            let mut cnt = 0.0_f32;
            for (tex_name, _) in &faces {
                let col = *prop_tex_colors
                    .entry(tex_name.as_str())
                    .or_insert_with(|| {
                        texture_bytes(textures, tex_name.as_str())
                            .ok()
                            .and_then(crate::drive::ground_color::average_texture_srgb)
                    });
                if let Some(c) = col {
                    sum[0] += c.r;
                    sum[1] += c.g;
                    sum[2] += c.b;
                    cnt += 1.0;
                }
            }
            if cnt > 0.0 {
                spec.color_srgb = Some(crate::gfx::Color::new(
                    sum[0] / cnt,
                    sum[1] / cnt,
                    sum[2] / cnt,
                    1.0,
                ));
            }
            cap_missing_bottom_faces(&mut faces);
            prop = Some(props.len());
            props.push(Prop::dynamic(spec));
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
                let is_horizontal = billboard.is_none() && {
                    let n = (triangle[1].position - triangle[0].position)
                        .cross(triangle[2].position - triangle[0].position);
                    let len_sq = n.length_squared();
                    len_sq > 1e-8
                        && (n.y / len_sq.sqrt()).abs() >= UNCOVERED_TERRAIN_SLOPE_MAX_NORMAL_Y
                };
                let is_bridge_deck =
                    is_horizontal && (name.starts_with("brg_") || name.starts_with("bdg_"));
                let is_coplanar_ground_sheet = backdrops
                    && is_horizontal
                    && terrain.is_some_and(|terrain| {
                        let centroid =
                            (triangle[0].position + triangle[1].position + triangle[2].position)
                                / 3.0;
                        terrain.ground(centroid.xz(), centroid.y).is_some_and(|g| {
                            (g.height - centroid.y).abs() <= COPLANAR_GROUND_SHEET_TOLERANCE_M
                        })
                    });
                if !is_bridge_deck && !is_coplanar_ground_sheet {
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
                    if (prop.is_none()
                        && billboard.is_none()
                        && is_continuous_barrier(name, backdrops))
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
            }
            if billboard.is_none() {
                // Paired back-to-back sponsor banners (`ban_*` in `temp.sht`) have their
                // authored vertex normals destroyed by opposite-face averaging: ~98% cancel to
                // Vec3::ZERO (rendered unlit/backlit) and the remaining ~2% retain normalized
                // floating-point noise like (±1, 0, 0). Some rotated objects in `temp.obj`/`temp.sht`
                // (notably `rsn_*` yellow sector signs) also keep unrotated canonical vertex normals
                // that disagree with the rotated triangle plane. Use the exact geometric face normal
                // on every triangle of such objects, and repair any zero normal on all other
                // non-billboard geometry.
                let force_face = (backdrops && object_has_zero_normals && name.starts_with("ban_"))
                    || object_has_misaligned_normals;
                repair_triangle_normals(&mut triangle, force_face);
            }
            if cloth_enabled && backdrops && billboard.is_none() && prop.is_none() && name.starts_with("ban_") {
                let idx = pending_ban_faces.len();
                let tex = texture_bytes(textures, name)?.to_vec();
                pending_ban_faces.push((idx, name.clone(), tex, triangle));
                pending_ban_meta.push((cell, double_sided, false, prop, stump, name.clone(), triangle));
                continue;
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
    if !pending_ban_faces.is_empty() {
        let (specs, consumed) = crate::drive::cloth::banner::extract_banner_specs(&pending_ban_faces);
        cloth_banners.extend(specs);
        for (idx, (cell, double_sided, _, prop, stump, name, triangle)) in
            pending_ban_meta.into_iter().enumerate()
        {
            if consumed.contains(&idx) {
                continue;
            }
            // Collision for all banner triangles is already inserted above; only restore visuals.
            let batch = scenery
                .get_mut(&name)
                .ok_or("Matériau du décor absent")?
                .cells
                .entry((cell.x, cell.y, double_sided))
                .or_default();
            for vertex in triangle {
                batch.push(SceneryVertex {
                    vertex,
                    billboard_offset: None,
                    prop,
                    pole_stump: stump,
                });
            }
        }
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

fn under_deck_wall_y_cap(tri: [Vec3; 3], face_normal: Vec3, terrain: &Terrain) -> Option<f32> {
    let max_y = tri[0].y.max(tri[1].y).max(tri[2].y);
    let centroid = (tri[0] + tri[1] + tri[2]) / 3.0;
    let horiz_n = face_normal.xz().normalize_or_zero();
    if horiz_n == Vec2::ZERO {
        return None;
    }
    let deck_y = terrain
        .heights_at(centroid.xz())
        .into_iter()
        .map(|(h, _)| h)
        .filter(|&h| {
            h >= max_y - UNDER_DECK_WALL_ABOVE_TOLERANCE_M
                && h <= max_y + UNDER_DECK_WALL_CLEARANCE_M
        })
        .min_by(|a, b| (a - max_y).abs().total_cmp(&(b - max_y).abs()))?;
    let pos_heights = terrain.heights_at(centroid.xz() + horiz_n * UNDER_DECK_WALL_SIDE_PROBE_M);
    let neg_heights = terrain.heights_at(centroid.xz() - horiz_n * UNDER_DECK_WALL_SIDE_PROBE_M);
    let is_step_side = |heights: &[(f32, u16)]| -> bool {
        let has_step = heights.iter().any(|&(h, _)| {
            h >= max_y - UNDER_DECK_WALL_CURB_MAX_DROP_M
                && h <= max_y - UNDER_DECK_WALL_CURB_MIN_DROP_M
        });
        let has_deck = heights.iter().any(|&(h, _)| (h - deck_y).abs() <= 0.15);
        has_step && !has_deck
    };
    if is_step_side(&pos_heights) || is_step_side(&neg_heights) {
        return None;
    }
    let mut min_deck_y = deck_y;
    for heights in [&pos_heights, &neg_heights] {
        for &(h, _) in heights {
            if (h - deck_y).abs() <= UNDER_DECK_WALL_DECK_BAND_M {
                min_deck_y = min_deck_y.min(h);
            }
        }
    }
    for v in tri {
        if v.y >= max_y - 0.15 {
            for (h, _) in terrain.heights_at(v.xz()) {
                if (h - deck_y).abs() <= UNDER_DECK_WALL_DECK_BAND_M {
                    min_deck_y = min_deck_y.min(h);
                }
            }
        }
    }
    Some(min_deck_y - UNDER_DECK_WALL_CLEARANCE_M)
}

fn clip_triangle_below_y(tri: [TexturedVertex; 3], y_cap: f32) -> Vec<[TexturedVertex; 3]> {
    let mut poly = [TexturedVertex {
        position: Vec3::ZERO,
        uv: Vec2::ZERO,
    }; 4];
    let mut count = 0usize;
    let lerp_v = |a: TexturedVertex, b: TexturedVertex| -> TexturedVertex {
        let dy = b.position.y - a.position.y;
        let t = if dy.abs() > 1e-8 {
            ((y_cap - a.position.y) / dy).clamp(0.0, 1.0)
        } else {
            0.0
        };
        TexturedVertex {
            position: a.position.lerp(b.position, t),
            uv: a.uv.lerp(b.uv, t),
        }
    };
    for i in 0..3 {
        let prev = tri[i];
        let curr = tri[(i + 1) % 3];
        let prev_in = prev.position.y <= y_cap;
        let curr_in = curr.position.y <= y_cap;
        match (prev_in, curr_in) {
            (true, true) => {
                poly[count] = curr;
                count += 1;
            }
            (true, false) => {
                poly[count] = lerp_v(prev, curr);
                count += 1;
            }
            (false, true) => {
                poly[count] = lerp_v(prev, curr);
                count += 1;
                poly[count] = curr;
                count += 1;
            }
            (false, false) => {}
        }
    }
    let mut out = Vec::with_capacity(2);
    if count >= 3 {
        out.push([poly[0], poly[1], poly[2]]);
    }
    if count == 4 {
        out.push([poly[0], poly[2], poly[3]]);
    }
    out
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

    #[test]
    fn add_uncovered_terrain_slopes_inserts_only_uncovered_mid_slopes() -> Result<()> {
        let mut png = Vec::new();
        image::RgbaImage::from_pixel(1, 1, image::Rgba([255, 255, 255, 255]))
            .write_to(&mut std::io::Cursor::new(&mut png), image::ImageFormat::Png)?;

        let make_tri = |pts: [Vec3; 3]| {
            pts.map(|position| StageVertex {
                position,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
            })
        };

        // Uncovered sloped embankment (~56 deg, abs_ny ~= 0.555, dy = 4.0) -> MUST be added.
        let uncovered_slope = [
            vec3(0.0, 0.0, 0.0),
            vec3(0.0, 0.0, 4.0),
            vec3(2.67, 4.0, 0.0),
        ];
        // Covered sloped face at x = 20..22.67 -> MUST NOT be added (matching Terrain face).
        let covered_slope = [
            vec3(20.0, 0.0, 0.0),
            vec3(20.0, 0.0, 4.0),
            vec3(22.67, 4.0, 0.0),
        ];
        // Uncovered flat triangle (abs_ny = 1.0) -> MUST NOT be added.
        let uncovered_flat = [
            vec3(40.0, 0.0, 0.0),
            vec3(40.0, 0.0, 4.0),
            vec3(44.0, 0.0, 0.0),
        ];
        // Uncovered near-vertical triangle (abs_ny < 0.35) -> handled by StageModel::load, NOT here.
        let uncovered_wall = [
            vec3(60.0, 0.0, 0.0),
            vec3(60.0, 0.0, 4.0),
            vec3(60.5, 4.0, 0.0),
        ];

        let mut vertices = Vec::new();
        vertices.extend(make_tri(uncovered_slope));
        vertices.extend(make_tri(covered_slope));
        vertices.extend(make_tri(uncovered_flat));
        vertices.extend(make_tri(uncovered_wall));

        let model = StageModel {
            ground: vec![GroundMaterial {
                name: "test_ground".to_owned(),
                repeat: false,
                texture: png,
                vertices,
            }],
            scenery: Vec::new(),
            cloth_banners: Vec::new(),
            props: Vec::new(),
            road_cables: Vec::new(),
            sky: None,
        };
        let terrain = Terrain::from_geometry(
            covered_slope.to_vec(),
            [(0u16, vec![[0, 1, 2]])],
        );
        let mut obstacles = Obstacles::default();
        let added = model.add_uncovered_terrain_slopes(&terrain, &mut obstacles)?;
        assert_eq!(added, 1, "expected only the uncovered slope to be added");
        assert_eq!(obstacles.face_count(), 1);
        Ok(())
    }

    #[test]
    fn enrich_placed_objects_skips_horizontal_bridge_deck_but_keeps_parapet() -> Result<()> {
        let mut png = Vec::new();
        image::RgbaImage::from_pixel(1, 1, image::Rgba([255, 255, 255, 255]))
            .write_to(&mut std::io::Cursor::new(&mut png), image::ImageFormat::Png)?;
        let make_tri = |pts: [Vec3; 3]| {
            pts.map(|position| StageVertex {
                position,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
            })
        };
        let deck = make_tri([
            vec3(0.0, 5.0, 0.0),
            vec3(4.0, 5.0, 0.0),
            vec3(0.0, 5.0, 4.0),
        ]);
        let parapet = make_tri([
            vec3(0.0, 5.0, 0.0),
            vec3(0.0, 6.0, 0.0),
            vec3(0.0, 5.0, 4.0),
        ]);
        let bank = ParsedObjectBank {
            texture_names: vec!["brg_wo2a".to_owned(), "brg_wo2c".to_owned()],
            objects: vec![ParsedObject {
                cell: IVec2::ZERO,
                flags: 0,
                billboard: None,
                faces: vec![(0, deck), (1, parapet)],
            }],
        };
        let mut textures = BTreeMap::new();
        textures.insert("brg_wo2a.dds", png.as_slice());
        textures.insert("brg_wo2c.dds", png.as_slice());
        let mut scenery = BTreeMap::new();
        let mut obstacles = Obstacles::default();
        let mut masks = BTreeMap::new();
        let mut props = Vec::new();
        let mut road_cables = Vec::new();
        let mut cloth_banners = Vec::new();
        enrich_placed_objects(
            bank,
            &textures,
            &mut scenery,
            &mut obstacles,
            &mut masks,
            &mut props,
            &mut road_cables,
            &mut cloth_banners,
            true,
            None,
        )?;
        assert_eq!(obstacles.face_count(), 1, "only vertical parapet should be solid");
        Ok(())
    }

    #[test]
    fn enrich_placed_objects_classifies_folding_bollards_with_size_guard() -> Result<()> {
        let mut png = Vec::new();
        image::RgbaImage::from_pixel(1, 1, image::Rgba([255, 255, 255, 255]))
            .write_to(&mut std::io::Cursor::new(&mut png), image::ImageFormat::Png)?;
        let make_tri = |pts: [Vec3; 3]| {
            pts.map(|position| StageVertex {
                position,
                normal: Vec3::Z,
                uv: Vec2::ZERO,
            })
        };
        let bollard_tri = make_tri([
            vec3(0.0, 0.0, 0.0),
            vec3(0.2, 0.0, 0.0),
            vec3(0.1, 1.0, 0.2),
        ]);
        let giant_bol_w1 = make_tri([
            vec3(5.0, 0.0, 0.0),
            vec3(5.24, 0.0, 0.0),
            vec3(5.12, 24.0, 0.23),
        ]);
        let stone_bollard = make_tri([
            vec3(10.0, 0.0, 0.0),
            vec3(10.64, 0.0, 0.0),
            vec3(10.32, 0.97, 0.64),
        ]);
        let bank = ParsedObjectBank {
            texture_names: vec![
                "bol_bw1a".to_owned(),
                "bol_w1".to_owned(),
                "stn_bl1a".to_owned(),
            ],
            objects: vec![
                ParsedObject {
                    cell: IVec2::ZERO,
                    flags: 0,
                    billboard: None,
                    faces: vec![(0, bollard_tri)],
                },
                ParsedObject {
                    cell: IVec2::ZERO,
                    flags: 0,
                    billboard: None,
                    faces: vec![(1, giant_bol_w1)],
                },
                ParsedObject {
                    cell: IVec2::ZERO,
                    flags: 0,
                    billboard: None,
                    faces: vec![(2, stone_bollard)],
                },
            ],
        };
        let mut textures = BTreeMap::new();
        textures.insert("bol_bw1a.dds", png.as_slice());
        textures.insert("bol_w1.dds", png.as_slice());
        textures.insert("stn_bl1a.dds", png.as_slice());
        let mut scenery = BTreeMap::new();
        let mut obstacles = Obstacles::default();
        let mut masks = BTreeMap::new();
        let mut props = Vec::new();
        let mut road_cables = Vec::new();
        let mut cloth_banners = Vec::new();
        enrich_placed_objects(
            bank,
            &textures,
            &mut scenery,
            &mut obstacles,
            &mut masks,
            &mut props,
            &mut road_cables,
            &mut cloth_banners,
            false,
            None,
        )?;
        assert_eq!(props.len(), 1, "only normal-sized bol_bw1a should become a prop");
        assert_eq!(obstacles.prop_face_count(), 1);
        let bol_bw1a_verts = scenery["bol_bw1a"].cells.values().next().unwrap();
        assert!(bol_bw1a_verts.iter().all(|v| v.prop == Some(0)));
        let bol_w1_verts = scenery["bol_w1"].cells.values().next().unwrap();
        assert!(bol_w1_verts.iter().all(|v| v.prop.is_none()));
        let stn_verts = scenery["stn_bl1a"].cells.values().next().unwrap();
        assert!(stn_verts.iter().all(|v| v.prop.is_none()));
        Ok(())
    }

    #[test]
    fn add_uncovered_drivable_ground_adds_connected_flat_verge_only() {
        let make_tri = |pts: [Vec3; 3]| {
            pts.map(|position| StageVertex {
                position,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
            })
        };
        let road = [
            vec3(0.0, 10.0, 0.0),
            vec3(4.0, 10.0, 0.0),
            vec3(0.0, 10.0, 4.0),
        ];
        // Shares edge (4,10,0)-(0,10,4) with the HPC road -> MUST be added as GRASS_VERGE_A.
        let connected_verge = [
            vec3(4.0, 10.0, 0.0),
            vec3(4.0, 10.0, 4.0),
            vec3(0.0, 10.0, 4.0),
        ];
        // High disconnected plateau (+5 m) -> MUST NOT be added.
        let high_plateau = [
            vec3(4.0, 15.0, 0.0),
            vec3(8.0, 15.0, 0.0),
            vec3(4.0, 15.0, 4.0),
        ];
        let mut verts = Vec::new();
        verts.extend(make_tri(road));
        verts.extend(make_tri(connected_verge));
        verts.extend(make_tri(high_plateau));
        let model = StageModel {
            ground: vec![GroundMaterial {
                name: "gr3_t4".to_owned(),
                repeat: false,
                texture: Vec::new(),
                vertices: verts,
            }],
            scenery: Vec::new(),
            cloth_banners: Vec::new(),
            props: Vec::new(),
            road_cables: Vec::new(),
            sky: None,
        };
        let mut terrain = Terrain::from_geometry(road.to_vec(), [(ASPHALT, vec![[0, 1, 2]])]);
        let added = model.add_uncovered_drivable_ground(&mut terrain);
        assert_eq!(added, 1, "only connected uncovered verge should be added");
        let verge = terrain.ground(vec2(3.0, 3.0), 10.0).expect("verge ground");
        assert_eq!(verge.surface, GRASS_VERGE_A);
        assert!((verge.height - 10.0).abs() < 0.01);
        assert!(terrain.ground(vec2(5.0, 1.0), 15.0).is_none());
    }

    #[test]
    fn scenery_retroreflectivity_matches_material_prefixes() {
        assert_eq!(scenery_retroreflectivity("sgn_chv"), 1.0);
        assert_eq!(scenery_retroreflectivity("sgn_chv_l"), 1.0);
        assert_eq!(scenery_retroreflectivity("sgn_chva"), 0.0);
        assert_eq!(scenery_retroreflectivity("tsn_turn"), 0.85);
        assert_eq!(scenery_retroreflectivity("sgn_warn"), 0.85);
        assert_eq!(scenery_retroreflectivity("rsn_100"), 0.55);
        assert_eq!(scenery_retroreflectivity("rsn_st1c"), 0.55);
        assert_eq!(scenery_retroreflectivity("rsn_st1b"), 0.0);
        assert_eq!(scenery_retroreflectivity("pst_white"), 0.35);
        assert_eq!(scenery_retroreflectivity("bol_red"), 0.35);
        assert_eq!(scenery_retroreflectivity("mrk_km"), 0.35);
        assert_eq!(scenery_retroreflectivity("del_01"), 0.35);
        assert_eq!(scenery_retroreflectivity("ban_michelin"), 0.0);
        assert_eq!(scenery_retroreflectivity("tre_pine"), 0.0);
        assert_eq!(scenery_retroreflectivity("bld_house"), 0.0);
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn audit_banners_real_stages() -> Result<()> {
        let game = installed_game();
        let f9_pos = vec3(-354.1291, 9.509617, 1017.35944);
        for (label, stage_rel, tex_rel) in [
            ("Australia 1", "Game/Tracks/Aus/aus01hi.bfl", "Game/Tracks/Aus/aushit.bfl"),
            ("Finland 1", "Game/Tracks/Finland/fin01hi.bfl", "Game/Tracks/Finland/finhit.bfl"),
            ("France 1", "Game/Tracks/France/fra01hi.bfl", "Game/Tracks/France/frahit.bfl"),
        ] {
            let stage_bytes = crate::decode(&game.join(stage_rel))?;
            let entries = crate::archive(&stage_bytes)?;
            let mut total_ban_objs = 0usize;
            for (bank_name, backdrops) in [("temp.obj", false), ("temp.sht", true)] {
                let bank = parse_placed_objects(entries[bank_name])?;
                let mut ban_count = 0usize;
                for (oi, obj) in bank.objects.iter().enumerate() {
                    let has_ban = obj.faces.iter().any(|(mat_idx, _)| {
                        bank.texture_names
                            .get(*mat_idx)
                            .is_some_and(|n| n.starts_with("ban_"))
                    });
                    if !has_ban {
                        continue;
                    }
                    ban_count += 1;
                    total_ban_objs += 1;
                    let mut min = Vec3::splat(f32::INFINITY);
                    let mut max = Vec3::splat(f32::NEG_INFINITY);
                    let mut uv_min = Vec2::splat(f32::INFINITY);
                    let mut uv_max = Vec2::splat(f32::NEG_INFINITY);
                    let mut tex_names = std::collections::BTreeSet::new();
                    for (mat_idx, tri) in &obj.faces {
                        tex_names.insert(bank.texture_names[*mat_idx].as_str());
                        for v in tri {
                            min = min.min(v.position);
                            max = max.max(v.position);
                            uv_min = uv_min.min(v.uv);
                            uv_max = uv_max.max(v.uv);
                        }
                    }
                    let center = (min + max) * 0.5;
                    let size = max - min;
                    let dist_f9 = center.distance(f9_pos);
                    if (label == "Australia 1" && dist_f9 < 40.0) || ban_count <= 5 {
                        eprintln!(
                            "[{label}] {bank_name} obj#{oi} backdrop={backdrops} billb={} flags=0x{:x} faces={} tex={tex_names:?} min=({:.2},{:.2},{:.2}) max=({:.2},{:.2},{:.2}) size=({:.2},{:.2},{:.2}) uv=({:.2},{:.2})..({:.2},{:.2}) dist_f9={:.1}m",
                            obj.billboard.is_some(),
                            obj.flags,
                            obj.faces.len(),
                            min.x, min.y, min.z,
                            max.x, max.y, max.z,
                            size.x, size.y, size.z,
                            uv_min.x, uv_min.y,
                            uv_max.x, uv_max.y,
                            dist_f9
                        );
                        if label == "Australia 1" && oi == 101 {
                            for (fi, (mat_idx, tri)) in obj.faces.iter().enumerate() {
                                let name = &bank.texture_names[*mat_idx];
                                eprintln!(
                                    "   face#{fi} {name}: ({:.2},{:.2},{:.2})[{:.2},{:.2}]  ({:.2},{:.2},{:.2})[{:.2},{:.2}]  ({:.2},{:.2},{:.2})[{:.2},{:.2}]",
                                    tri[0].position.x, tri[0].position.y, tri[0].position.z, tri[0].uv.x, tri[0].uv.y,
                                    tri[1].position.x, tri[1].position.y, tri[1].position.z, tri[1].uv.x, tri[1].uv.y,
                                    tri[2].position.x, tri[2].position.y, tri[2].position.z, tri[2].uv.x, tri[2].uv.y,
                                );
                            }
                        }
                    }
                }
                eprintln!("[{label}] {bank_name}: {ban_count} objets ban_*");
            }
            eprintln!("[{label}] TOTAL ban_*: {total_ban_objs} (tex_rel={tex_rel})");
        }
        Ok(())
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn audit_italy_1_f9_headlights_and_signs() -> Result<()> {
        let game = installed_game();
        let stage_bytes = crate::decode(&game.join("Game/Tracks/Italy/ita01hi.bfl"))?;
        let tex_bytes = crate::decode(&game.join("Game/Tracks/Italy/itahit.bfl"))?;
        let entries = crate::archive(&stage_bytes)?;
        let textures = crate::archive(&tex_bytes)?;
        let (model, _obstacles) = StageModel::load(&entries, &textures)?;

        let poses: [(&str, Vec3, f32); 3] = [
            ("f9-002", vec3(-262.35422, 26.606276, 893.14935), 1.8666595),
            ("f9-004", vec3(-332.06885, 55.627293, 289.2797), 3.1083724),
            ("f9-005", vec3(-512.8609, 72.869865, 152.7202), 5.0283813),
        ];

        for (bank_name, backdrops) in [("temp.obj", false), ("temp.sht", true)] {
            let bank = parse_placed_objects(entries[bank_name])?;
            for (label, pos, heading) in poses {
                let fwd = vec3(heading.sin(), 0.0, heading.cos());
                eprintln!("\n=== [{label}] {bank_name} (backdrop={backdrops}) pos=({:.2},{:.2},{:.2}) fwd=({:.2},{:.2}) ===",
                    pos.x, pos.y, pos.z, fwd.x, fwd.z);
                for (oi, obj) in bank.objects.iter().enumerate() {
                    if obj.faces.is_empty() {
                        continue;
                    }
                    let mut min = Vec3::splat(f32::INFINITY);
                    let mut max = Vec3::splat(f32::NEG_INFINITY);
                    let mut tex_names = std::collections::BTreeSet::new();
                    for (mat_idx, tri) in &obj.faces {
                        tex_names.insert(bank.texture_names[*mat_idx].as_str());
                        for v in tri {
                            min = min.min(v.position);
                            max = max.max(v.position);
                        }
                    }
                    let center = (min + max) * 0.5;
                    let dist = center.distance(pos);
                    let is_sign = tex_names.iter().any(|n| {
                        n.starts_with("tsn_")
                            || n.starts_with("sgn_")
                            || n.starts_with("rsn_")
                            || n.starts_with("pst_")
                            || n.starts_with("bol_")
                            || n.starts_with("mrk_")
                            || n.starts_with("del_")
                    });
                    if dist > 48.0 || (!is_sign && dist > 18.0) {
                        continue;
                    }
                    let rel = (center - pos).normalize_or_zero();
                    let ahead = rel.dot(fwd);
                    if ahead < -0.2 && dist > 8.0 {
                        continue;
                    }
                    let mut zero_n = 0usize;
                    let mut neg_dot = 0usize;
                    let mut min_dot = 1.0_f32;
                    let mut max_dot = -1.0_f32;
                    for (_mat_idx, tri) in &obj.faces {
                        let fn_v = (tri[1].position - tri[0].position)
                            .cross(tri[2].position - tri[0].position)
                            .normalize_or_zero();
                        for v in tri {
                            if v.normal.length_squared() < 1e-4 {
                                zero_n += 1;
                            } else if fn_v.length_squared() > 1e-6 {
                                let d = v.normal.normalize().dot(fn_v);
                                if d < 0.0 {
                                    neg_dot += 1;
                                }
                                min_dot = min_dot.min(d);
                                max_dot = max_dot.max(d);
                            }
                        }
                    }
                    eprintln!(
                        "  obj#{oi} dist={dist:.1}m ahead={ahead:.2} billb={} flags=0x{:x} faces={} tex={tex_names:?} center=({:.2},{:.2},{:.2}) zero_n={zero_n} neg_dot={neg_dot} dot=[{min_dot:.2},{max_dot:.2}]",
                        obj.billboard.is_some(),
                        obj.flags,
                        obj.faces.len(),
                        center.x, center.y, center.z,
                    );
                    if is_sign && dist < 38.0 {
                        for (fi, (mat_idx, tri)) in obj.faces.iter().enumerate() {
                            let name = &bank.texture_names[*mat_idx];
                            if !name.starts_with("rsn_st1c") && fi >= 2 {
                                continue;
                            }
                            let fn_v = (tri[1].position - tri[0].position)
                                .cross(tri[2].position - tri[0].position)
                                .normalize_or_zero();
                            let d0 = if tri[0].normal.length_squared() > 1e-4 { tri[0].normal.normalize().dot(fn_v) } else { 0.0 };
                            if name.starts_with("rsn_st1c") && fi > 18 {
                                continue;
                            }
                            eprintln!(
                                "    tri#{fi} {name} dot={d0:.2} face_n=({:.2},{:.2},{:.2}) vn0=({:.2},{:.2},{:.2})",
                                fn_v.x, fn_v.y, fn_v.z,
                                tri[0].normal.x, tri[0].normal.y, tri[0].normal.z,
                            );
                        }
                    }
                }
            }
        }

        // Also check loaded StageModel scenery prop/retro stats near F9 poses.
        eprintln!("\n=== Loaded StageModel scenery near F9 poses (props total={}) ===", model.props.len());
        let mut retro_mats = 0usize;
        for (mi, mat) in model.scenery.iter().enumerate() {
            if mat.retroreflectivity > 0.0 {
                retro_mats += 1;
            }
            for ((cx, cz, double_sided), verts) in &mat.cells {
                for (label, pos, _) in poses {
                    let mut near_prop_verts = 0usize;
                    let mut near_verts = 0usize;
                    let mut near_bb_verts = 0usize;
                    let mut sample_min_d = f32::INFINITY;
                    let mut sample_n = Vec3::ZERO;
                    for sv in verts {
                        let d = sv.vertex.position.distance(pos);
                        if d < 28.0 {
                            near_verts += 1;
                            if sv.prop.is_some() {
                                near_prop_verts += 1;
                            }
                            if sv.billboard_offset.is_some() {
                                near_bb_verts += 1;
                            }
                            if d < sample_min_d {
                                sample_min_d = d;
                                sample_n = sv.vertex.normal;
                            }
                        }
                    }
                    if near_prop_verts > 0 || (mat.retroreflectivity > 0.0 && near_verts > 0) {
                        eprintln!(
                            "  [{label}] mat#{mi} cell=({cx},{cz}) ds={double_sided} retro={:.2} near={near_verts} prop={near_prop_verts} bb={near_bb_verts} min_d={sample_min_d:.1}m sample_n=({:.2},{:.2},{:.2})",
                            mat.retroreflectivity, sample_n.x, sample_n.y, sample_n.z
                        );
                    }
                }
            }
        }
        // Global normal alignment check across all Italy 1 non-billboard objects.
        for (bank_name, _backdrops) in [("temp.obj", false), ("temp.sht", true)] {
            let bank = parse_placed_objects(entries[bank_name])?;
            let mut total_objs = 0usize;
            let mut objs_with_bad_n = 0usize;
            let mut total_tris = 0usize;
            let mut bad_tris = 0usize;
            let mut neg_tris = 0usize;
            for obj in &bank.objects {
                if obj.billboard.is_some() || obj.faces.is_empty() {
                    continue;
                }
                total_objs += 1;
                let mut obj_bad = false;
                for (_mat_idx, tri) in &obj.faces {
                    let fn_v = (tri[1].position - tri[0].position)
                        .cross(tri[2].position - tri[0].position)
                        .normalize_or_zero();
                    if fn_v.length_squared() < 1e-6 {
                        continue;
                    }
                    total_tris += 1;
                    let any_bad = tri.iter().any(|v| {
                        v.normal.length_squared() > 1e-4 && v.normal.normalize().dot(fn_v) < 0.2
                    });
                    let any_neg = tri.iter().any(|v| {
                        v.normal.length_squared() > 1e-4 && v.normal.normalize().dot(fn_v) < -0.1
                    });
                    if any_bad {
                        bad_tris += 1;
                        obj_bad = true;
                    }
                    if any_neg {
                        neg_tris += 1;
                    }
                }
                if obj_bad {
                    objs_with_bad_n += 1;
                }
            }
            eprintln!("GLOBAL [{bank_name}]: objs={total_objs} objs_with_bad_n={objs_with_bad_n} tris={total_tris} bad_tris(dot<0.2)={bad_tris} neg_tris(dot<-0.1)={neg_tris}");
        }
        eprintln!("StageModel scenery mats={} retro_mats={retro_mats}", model.scenery.len());
        Ok(())
    }

    #[test]
    #[ignore = "requiert l’installation PC"]
    fn audit_finland_1_signs_and_chevrons() -> Result<()> {
        let game = installed_game();
        let stage_bytes = crate::decode(&game.join("Game/Tracks/Finland/fin01hi.bfl"))?;
        let tex_bytes = crate::decode(&game.join("Game/Tracks/Finland/finhit.bfl"))?;
        let entries = crate::archive(&stage_bytes)?;
        let textures = crate::archive(&tex_bytes)?;

        for tname in ["sgn_chv", "sgn_chva", "rsn_st1b", "rsn_st1c", "rsn_st2b", "rsn_st3b"] {
            if let Ok(bytes) = texture_bytes(&textures, tname) {
                let (w, h, rgba) = if bytes.starts_with(b"DDS ") {
                    let img = image_dds::image_from_dds(
                        &image_dds::ddsfile::Dds::read(std::io::Cursor::new(bytes))?,
                        0,
                    )?;
                    (img.width(), img.height(), img.into_raw())
                } else {
                    let img = crate::gfx::Image::from_file_with_format(bytes, None)?;
                    (u32::from(img.width), u32::from(img.height), img.bytes)
                };
                let mut sum_r = 0u64;
                let mut sum_g = 0u64;
                let mut sum_b = 0u64;
                let mut yellow_px = 0u64;
                let mut dark_px = 0u64;
                let mut opaque_px = 0u64;
                for px in rgba.chunks_exact(4) {
                    if px[3] < 128 {
                        continue;
                    }
                    opaque_px += 1;
                    sum_r += px[0] as u64;
                    sum_g += px[1] as u64;
                    sum_b += px[2] as u64;
                    if px[0] > 160 && px[1] > 130 && px[2] < 90 {
                        yellow_px += 1;
                    }
                    if px[0] < 60 && px[1] < 60 && px[2] < 60 {
                        dark_px += 1;
                    }
                }
                let n = opaque_px.max(1);
                eprintln!(
                    "TEX {tname}: {w}x{h} opaque={opaque_px} avg_rgb=({},{},{}) yellow={yellow_px} dark={dark_px}",
                    sum_r / n, sum_g / n, sum_b / n
                );
            }
        }

        for (bank_name, backdrops) in [("temp.obj", false), ("temp.sht", true)] {
            let bank = parse_placed_objects(entries[bank_name])?;
            let mut tex_counts: BTreeMap<String, usize> = BTreeMap::new();
            let mut sign_objs = 0usize;
            let mut chevron_samples = Vec::new();
            for (oi, obj) in bank.objects.iter().enumerate() {
                if obj.faces.is_empty() {
                    continue;
                }
                let mut obj_tex = std::collections::BTreeSet::new();
                for (mat_idx, _) in &obj.faces {
                    if let Some(name) = bank.texture_names.get(*mat_idx) {
                        *tex_counts.entry(name.clone()).or_default() += 1;
                        obj_tex.insert(name.as_str());
                    }
                }
                let is_sign_like = obj_tex.iter().any(|n| {
                    n.starts_with("sgn_")
                        || n.starts_with("tsn_")
                        || n.starts_with("rsn_")
                        || n.starts_with("pst_")
                        || n.starts_with("bol_")
                        || n.starts_with("mrk_")
                        || n.starts_with("del_")
                        || n.starts_with("chv_")
                        || n.starts_with("arw_")
                        || n.starts_with("trf_")
                        || n.starts_with("brd_")
                        || n.starts_with("adv_")
                        || n.contains("chv")
                        || n.contains("sgn")
                        || n.contains("sign")
                        || n.contains("chev")
                        || n.contains("arw")
                });
                if !is_sign_like {
                    continue;
                }
                sign_objs += 1;
                let mut min = Vec3::splat(f32::INFINITY);
                let mut max = Vec3::splat(f32::NEG_INFINITY);
                let mut zero_n = 0usize;
                let mut neg_dot = 0usize;
                let mut min_dot = 1.0_f32;
                let mut first_face_n = Vec3::ZERO;
                let mut first_vn = Vec3::ZERO;
                let mut face_normals_per_tex: BTreeMap<&str, Vec<Vec3>> = BTreeMap::new();
                for (fi, (mat_idx, tri)) in obj.faces.iter().enumerate() {
                    let tname = bank.texture_names[*mat_idx].as_str();
                    let fn_v = (tri[1].position - tri[0].position)
                        .cross(tri[2].position - tri[0].position)
                        .normalize_or_zero();
                    face_normals_per_tex.entry(tname).or_default().push(fn_v);
                    if fi == 0 {
                        first_face_n = fn_v;
                        first_vn = tri[0].normal.normalize_or_zero();
                    }
                    for v in tri {
                        min = min.min(v.position);
                        max = max.max(v.position);
                        if v.normal.length_squared() < 1e-4 {
                            zero_n += 1;
                        } else if fn_v.length_squared() > 1e-6 {
                            let d = v.normal.normalize().dot(fn_v);
                            if d < 0.0 {
                                neg_dot += 1;
                            }
                            min_dot = min_dot.min(d);
                        }
                    }
                }
                let size = max - min;
                let center = (min + max) * 0.5;
                let is_big_chevron = obj_tex.iter().any(|n| n.contains("chv"))
                    || (size.x.max(size.z) >= 1.5 && size.y >= 0.8 && obj_tex.iter().any(|n| n.starts_with("sgn_") || n.starts_with("tsn_")));
                if is_big_chevron && chevron_samples.len() < 18 {
                    chevron_samples.push((
                        oi,
                        obj.billboard.is_some(),
                        obj.flags,
                        obj.faces.len(),
                        obj_tex.iter().map(|s| s.to_string()).collect::<Vec<_>>(),
                        center,
                        size,
                        zero_n,
                        neg_dot,
                        min_dot,
                        first_face_n,
                        first_vn,
                        face_normals_per_tex
                            .into_iter()
                            .map(|(k, v)| (k.to_string(), v.len(), v.first().copied().unwrap_or(Vec3::ZERO)))
                            .collect::<Vec<_>>(),
                    ));
                }
            }

            // Print all non-obvious prefixes/textures so we don't miss Finnish chevron names.
            let mut prefixes: BTreeMap<String, usize> = BTreeMap::new();
            for (name, count) in &tex_counts {
                let prefix = name.split('_').next().unwrap_or(name).to_string();
                *prefixes.entry(prefix).or_default() += count;
            }
            eprintln!("\n=== FINLAND 1 [{bank_name}] (backdrop={backdrops}) ===");
            eprintln!("Prefixes (prefix -> tri count): {prefixes:?}");
            let mut interesting_tex = Vec::new();
            for (name, count) in &tex_counts {
                if !name.starts_with("tre_")
                    && !name.starts_with("tsh_")
                    && !name.starts_with("tresh")
                    && !name.starts_with("grs_")
                    && !name.starts_with("shr_")
                    && !name.starts_with("bsh_")
                    && !name.starts_with("rck_")
                    && !name.starts_with("rok_")
                    && !name.starts_with("ban_")
                    && !name.starts_with("spe_")
                    && !name.starts_with("crd_")
                    && !name.starts_with("car_")
                    && !name.starts_with("veh_")
                    && !name.starts_with("hse_")
                    && !name.starts_with("bld_")
                    && !name.starts_with("fen_")
                    && !name.starts_with("log_")
                    && !name.starts_with("wtr_")
                    && !name.starts_with("cl_")
                {
                    interesting_tex.push(format!("{name}({count})"));
                }
            }
            eprintln!("Interesting textures ({}): {}", interesting_tex.len(), interesting_tex.join(", "));
            eprintln!("Sign-like objects: {sign_objs}, big chevron samples: {}", chevron_samples.len());
            for (oi, bb, flags, nf, tex, c, sz, zero_n, neg_dot, min_dot, fn0, vn0, per_tex) in chevron_samples {
                eprintln!(
                    "  obj#{oi} bb={bb} flags=0x{flags:x} faces={nf} tex={tex:?} center=({:.2},{:.2},{:.2}) size=({:.2},{:.2},{:.2}) zero_n={zero_n} neg_dot={neg_dot} min_dot={min_dot:.2} fn0=({:.2},{:.2},{:.2}) vn0=({:.2},{:.2},{:.2})",
                    c.x, c.y, c.z, sz.x, sz.y, sz.z, fn0.x, fn0.y, fn0.z, vn0.x, vn0.y, vn0.z
                );
                if per_tex.len() > 1 {
                    for (t, cnt, n) in per_tex {
                        eprintln!("    subtex {t}: {cnt} tris, n0=({:.2},{:.2},{:.2})", n.x, n.y, n.z);
                    }
                }
            }
        }
        Ok(())
    }

    #[test]
    fn cap_missing_bottom_faces_closes_open_bale_with_downward_uv_copy() {
        let side = "hay_ba1c".to_owned();
        let top = "hay_ba1a".to_owned();
        let v = |x, y, z, u, vt| StageVertex {
            position: vec3(x, y, z),
            normal: Vec3::Y,
            uv: vec2(u, vt),
        };
        let mut faces = vec![
            // Top quad (normal +Y after CCW in right-handed space)
            (&top, [v(-1.0, 0.7, -0.5, 0.0, 0.0), v(-1.0, 0.7, 0.5, 0.0, 0.5), v(1.0, 0.7, 0.5, 1.0, 0.5)]),
            (&top, [v(-1.0, 0.7, -0.5, 0.0, 0.0), v(1.0, 0.7, 0.5, 1.0, 0.5), v(1.0, 0.7, -0.5, 1.0, 0.0)]),
            // One side quad down to y = 0.0 so corner lookup snaps to exact authored base
            (&side, [v(-1.0, 0.0, -0.5, 0.0, 1.0), v(1.0, 0.0, -0.5, 1.0, 1.0), v(1.0, 0.7, -0.5, 1.0, 0.5)]),
        ];
        cap_missing_bottom_faces(&mut faces);
        assert_eq!(faces.len(), 5, "should synthesize 2 bottom tris");
        let bot: Vec<_> = faces.iter().skip(3).collect();
        for (mat, tri) in &bot {
            assert_eq!(mat.as_str(), "hay_ba1a");
            let n = (tri[1].position - tri[0].position)
                .cross(tri[2].position - tri[0].position)
                .normalize_or_zero();
            assert!(n.y < -0.9, "bottom cap normal must point outward (-Y), got {n:?}");
            assert!(tri.iter().all(|vv| vv.position.y.abs() < 1e-4));
        }
        // Calling a second time must be a no-op now that bottom faces exist.
        cap_missing_bottom_faces(&mut faces);
        assert_eq!(faces.len(), 5);
    }

    #[test]
    fn clip_triangle_below_y_splits_and_interpolates_uv() {
        let tv = |x: f32, y: f32, z: f32, u: f32, v: f32| TexturedVertex {
            position: vec3(x, y, z),
            uv: vec2(u, v),
        };
        let y_cap = 2.0;

        // All below: unchanged single triangle.
        let all_below = [
            tv(0.0, 0.0, 0.0, 0.0, 0.0),
            tv(2.0, 1.0, 0.0, 1.0, 0.5),
            tv(0.0, 2.0, 0.0, 0.0, 1.0),
        ];
        let out = clip_triangle_below_y(all_below, y_cap);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0][2].position, all_below[2].position);
        assert_eq!(out[0][2].uv, all_below[2].uv);

        // All above: dropped.
        let all_above = [
            tv(0.0, 3.0, 0.0, 0.0, 0.0),
            tv(2.0, 4.0, 0.0, 1.0, 0.0),
            tv(0.0, 5.0, 0.0, 0.0, 1.0),
        ];
        assert!(clip_triangle_below_y(all_above, y_cap).is_empty());

        // One vertex above: split into 2 triangles with y <= y_cap and interpolated UVs.
        let one_above = [
            tv(0.0, 0.0, 0.0, 0.0, 0.0),
            tv(2.0, 0.0, 0.0, 1.0, 0.0),
            tv(0.0, 4.0, 0.0, 0.0, 1.0),
        ];
        let out = clip_triangle_below_y(one_above, y_cap);
        assert_eq!(out.len(), 2);
        for tri in &out {
            for v in tri {
                assert!(v.position.y <= y_cap + 1e-5, "got y={}", v.position.y);
            }
        }
        let clipped_mid_left = out
            .iter()
            .flatten()
            .find(|v| (v.position - vec3(0.0, 2.0, 0.0)).length() < 1e-4)
            .expect("expected midpoint on left edge");
        assert!((clipped_mid_left.uv - vec2(0.0, 0.5)).length() < 1e-4);
        let clipped_mid_hyp = out
            .iter()
            .flatten()
            .find(|v| (v.position - vec3(1.0, 2.0, 0.0)).length() < 1e-4)
            .expect("expected midpoint on hypotenuse");
        assert!((clipped_mid_hyp.uv - vec2(0.5, 0.5)).length() < 1e-4);

        // Two vertices above: clipped down to 1 triangle.
        let two_above = [
            tv(0.0, 0.0, 0.0, 0.0, 0.0),
            tv(2.0, 4.0, 0.0, 1.0, 1.0),
            tv(0.0, 4.0, 0.0, 0.0, 1.0),
        ];
        let out = clip_triangle_below_y(two_above, y_cap);
        assert_eq!(out.len(), 1);
        for v in &out[0] {
            assert!(v.position.y <= y_cap + 1e-5, "got y={}", v.position.y);
        }
        let hyp = out[0]
            .iter()
            .find(|v| (v.position - vec3(1.0, 2.0, 0.0)).length() < 1e-4)
            .expect("expected midpoint on right edge");
        assert!((hyp.uv - vec2(0.5, 0.5)).length() < 1e-4);
    }

    #[test]
    fn enrich_placed_objects_skips_coplanar_ground_sheet_in_backdrops() -> Result<()> {
        let mut png = Vec::new();
        image::RgbaImage::from_pixel(1, 1, image::Rgba([255, 255, 255, 255]))
            .write_to(&mut std::io::Cursor::new(&mut png), image::ImageFormat::Png)?;
        let make_tri = |pts: [Vec3; 3]| {
            pts.map(|position| StageVertex {
                position,
                normal: Vec3::Y,
                uv: Vec2::ZERO,
            })
        };
        let terrain = Terrain::from_geometry(
            vec![
                vec3(-10.0, 0.0, -10.0),
                vec3(10.0, 0.0, -10.0),
                vec3(10.0, 0.0, 10.0),
                vec3(-10.0, 0.0, 10.0),
            ],
            [(15u16, vec![[0, 1, 2], [0, 2, 3]])],
        );
        let coplanar_sheet = make_tri([
            vec3(0.0, -0.02, 0.0),
            vec3(4.0, 0.0, 0.0),
            vec3(0.0, -0.01, 4.0),
        ]);
        let raised_cap = make_tri([
            vec3(0.0, 0.25, 0.0),
            vec3(4.0, 0.25, 0.0),
            vec3(0.0, 0.25, 4.0),
        ]);
        let vertical_wall = make_tri([
            vec3(0.0, 0.0, 0.0),
            vec3(0.0, 1.0, 0.0),
            vec3(0.0, 0.0, 4.0),
        ]);
        let bank = ParsedObjectBank {
            texture_names: vec!["g_1a".to_owned(), "vlwallb".to_owned()],
            objects: vec![ParsedObject {
                cell: IVec2::ZERO,
                flags: 0,
                billboard: None,
                faces: vec![
                    (0, coplanar_sheet),
                    (1, raised_cap),
                    (1, vertical_wall),
                ],
            }],
        };
        let mut textures = BTreeMap::new();
        textures.insert("g_1a.dds", png.as_slice());
        textures.insert("vlwallb.dds", png.as_slice());
        let mut scenery = BTreeMap::new();
        let mut obstacles = Obstacles::default();
        let mut masks = BTreeMap::new();
        let mut props = Vec::new();
        let mut road_cables = Vec::new();
        let mut cloth_banners = Vec::new();
        enrich_placed_objects(
            bank,
            &textures,
            &mut scenery,
            &mut obstacles,
            &mut masks,
            &mut props,
            &mut road_cables,
            &mut cloth_banners,
            true,
            Some(&terrain),
        )?;
        assert_eq!(
            obstacles.face_count(),
            2,
            "coplanar g_1a sheet should be skipped while raised cap and vertical wall stay solid"
        );
        assert!(
            scenery["g_1a"].cells.values().map(Vec::len).sum::<usize>() == 3,
            "visual g_1a sheet must remain rendered"
        );
        Ok(())
    }

    #[test]
    fn under_deck_wall_y_cap_trims_abutment_but_preserves_parapet_and_curb() {
        // Bridge deck at y = -6.02 spanning x in [-10, 10], z in [-10, 10].
        let deck_terrain = Terrain::from_geometry(
            vec![
                vec3(-10.0, -6.02, -10.0),
                vec3(10.0, -6.02, -10.0),
                vec3(10.0, -6.02, 10.0),
                vec3(-10.0, -6.02, 10.0),
            ],
            [(15u16, vec![[0, 1, 2], [0, 2, 3]])],
        );
        // Under-deck abutment wall slightly poking through deck (-6.01 vs -6.02).
        let abutment = [
            vec3(-2.0, -8.91, 0.0),
            vec3(2.0, -8.91, 0.0),
            vec3(0.0, -6.01, 0.0),
        ];
        let abutment_n = (abutment[1] - abutment[0]).cross(abutment[2] - abutment[0]);
        let cap = under_deck_wall_y_cap(abutment, abutment_n, &deck_terrain)
            .expect("under-deck abutment should be capped");
        assert!(
            (cap - (-6.27)).abs() < 1e-3 && cap <= -6.25,
            "expected cap around -6.27, got {cap}"
        );

        // Bridge parapet rising above the deck (-6.01 to -5.41).
        let parapet = [
            vec3(-2.0, -6.01, 0.0),
            vec3(2.0, -6.01, 0.0),
            vec3(0.0, -5.41, 0.0),
        ];
        let parapet_n = (parapet[1] - parapet[0]).cross(parapet[2] - parapet[0]);
        assert!(
            under_deck_wall_y_cap(parapet, parapet_n, &deck_terrain).is_none(),
            "parapet above deck must not be trimmed"
        );

        // 30 cm curb: lower road at 11.30 on +z side, upper island at 11.76 on -z side.
        let curb_terrain = Terrain::from_geometry(
            vec![
                // Lower road (z >= 0)
                vec3(-5.0, 11.30, 0.0),
                vec3(5.0, 11.30, 0.0),
                vec3(5.0, 11.30, 5.0),
                vec3(-5.0, 11.30, 5.0),
                // Upper island (z <= 0)
                vec3(-5.0, 11.60, -5.0),
                vec3(5.0, 11.60, -5.0),
                vec3(5.0, 11.60, 0.0),
                vec3(-5.0, 11.60, 0.0),
            ],
            [(21u16, vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])],
        );
        let curb = [
            vec3(-2.0, 11.30, 0.0),
            vec3(2.0, 11.30, 0.0),
            vec3(0.0, 11.60, 0.0),
        ];
        let curb_n = (curb[1] - curb[0]).cross(curb[2] - curb[0]);
        assert!(
            under_deck_wall_y_cap(curb, curb_n, &curb_terrain).is_none(),
            "30 cm curb/step must be protected"
        );

        // Overpass pier: upper deck at 4.07, lower road at 0.0 (4.07 m below).
        let overpass_terrain = Terrain::from_geometry(
            vec![
                // Upper deck
                vec3(-10.0, 4.07, -10.0),
                vec3(10.0, 4.07, -10.0),
                vec3(10.0, 4.07, 10.0),
                vec3(-10.0, 4.07, 10.0),
                // Lower road
                vec3(-10.0, 0.0, -10.0),
                vec3(10.0, 0.0, -10.0),
                vec3(10.0, 0.0, 10.0),
                vec3(-10.0, 0.0, 10.0),
            ],
            [(15u16, vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])],
        );
        let pier = [
            vec3(-2.0, 0.0, 0.0),
            vec3(2.0, 0.0, 0.0),
            vec3(0.0, 4.07, 0.0),
        ];
        let pier_n = (pier[1] - pier[0]).cross(pier[2] - pier[0]);
        let pier_cap = under_deck_wall_y_cap(pier, pier_n, &overpass_terrain)
            .expect("overpass pier top should be capped below upper deck");
        assert!(
            (pier_cap - 3.82).abs() < 1e-3,
            "expected overpass pier cap around 3.82, got {pier_cap}"
        );
    }
}
