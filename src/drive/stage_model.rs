use macroquad::prelude::*;
use std::collections::BTreeMap;

use super::{
    obstacles::Obstacles,
    poles::{PoleFace, split_pole},
    props::Prop,
    texture_mask::{TextureMask, TexturedVertex},
    track_to_world,
};
use crate::{
    Result,
    car::{HEADER_SIZE, MESH_SIZE, TRIANGLE_SIZE, VERTEX_SIZE, records, texture_names},
    field, u16_at, u32_at,
};

const SECTOR_SIZE: usize = 0x88;
const PORTAL_SIZE: usize = 0x1c;
const OBJECT_SIZE: usize = 0xa0;
pub(super) const SCENERY_CELL_SIZE: f32 = 64.0;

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
        let mut masks = BTreeMap::new();
        let mut props = Vec::new();
        for (name, backdrops) in [("temp.obj", false), ("temp.sht", true)] {
            let count = load_objects(
                entry(name)?,
                textures,
                &mut scenery,
                &mut obstacles,
                &mut masks,
                &mut props,
                backdrops,
            )
            .map_err(|error| format!("{name} : {error}"))?;
            println!("Spéciale PC : {count} objets avec collision dans {name}");
        }
        let model = Self {
            ground,
            scenery: scenery.into_values().collect(),
            props,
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

    let mut materials = texture_names(data)?
        .into_iter()
        .map(|name| {
            Ok(GroundMaterial {
                repeat: false,
                texture: texture_bytes(textures, &name)?.to_vec(),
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
            let material = materials
                .get_mut(u32_at(face, 4)? as usize)
                .ok_or("Indice de texture du sol hors limites")?;
            let mut triangle = read_triangle(face, local_vertices)?;
            reflect_triangle(&mut triangle);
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

fn is_shrub(name: &str) -> bool {
    name.starts_with("shr_") || name.starts_with("bsh_")
}

fn load_objects(
    data: &[u8],
    textures: &BTreeMap<&str, &[u8]>,
    scenery: &mut BTreeMap<String, SceneryMaterial>,
    obstacles: &mut Obstacles,
    masks: &mut BTreeMap<String, TextureMask>,
    props: &mut Vec<Prop>,
    backdrops: bool,
) -> Result<usize> {
    if field::<4>(data, 0)? != *b"PP_F"
        || [0x18, 0x1a, 0x1e, 0x28]
            .into_iter()
            .any(|offset| u16_at(data, offset).ok() != Some(0))
    {
        return Err("Le fichier de décor doit contenir des maillages d’objets placés".into());
    }
    let count = usize::from(u16_at(data, 0x1c)?);
    let meshes = records(data, HEADER_SIZE, count, MESH_SIZE)?;
    let objects = records(data, HEADER_SIZE + meshes.len(), count, OBJECT_SIZE)?;
    let geometry = MeshData::load(data, HEADER_SIZE + meshes.len() + objects.len())?;
    let names = texture_names(data)?;
    for name in &names {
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

    let fixed = |object: &[u8], offset| -> Result<f32> {
        Ok(i32::from_le_bytes(field(object, offset)?) as f32 / 65_536.0)
    };
    let mut placed = 0;
    for object in objects.chunks_exact(OBJECT_SIZE) {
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
        let mut faces = triangles
            .chunks_exact(TRIANGLE_SIZE)
            .map(|face| {
                let name = names
                    .get(u32_at(face, 4)? as usize)
                    .ok_or("Indice de texture du décor hors limites")?;
                let mut triangle = read_triangle(face, vertices)?;
                if billboard.is_none() {
                    reflect_triangle(&mut triangle);
                }
                Ok((name, triangle))
            })
            .collect::<Result<Vec<_>>>()?;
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
                matches!(name.as_str(), "tsn_rd1a" | "tsn_yl1a") || name.starts_with("sgn_chv")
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
        let pole_family = |name: &str| match name {
            "bld_p1a" | "bld_p1b" => Some("bld_p1"),
            "tel_pl1a" | "tel_pl1b" => Some("tel_pl1"),
            "ple_tl2a" | "ple_tl2b" | "ple_tl2c" | "ple_tl2d" => Some("ple_tl2"),
            "ple_lm1a" => Some("ple_lm1"),
            "tpl_f1a" => Some("tpl_f1"),
            _ => None,
        };
        let mut split = Vec::new();
        let mut pole_foot = None;
        if !backdrops
            && billboard.is_none()
            && let Some(family) = faces.first().and_then(|(name, _)| pole_family(name))
            && faces
                .iter()
                .all(|(name, _)| pole_family(name) == Some(family))
        {
            let (pole, sections) = split_pole(&faces);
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
            } else if !woody_billboard && !cap {
                let (_, scale) = billboard.unwrap_or((Vec3::ZERO, Vec3::ONE));
                mask.clip(
                    triangle.map(|vertex| TexturedVertex {
                        position: vertex.position * scale,
                        uv: vertex.uv,
                    }),
                    |face| {
                        if let Some(prop) = prop {
                            if let Some(foot) = pole_foot {
                                obstacles.insert_pole(prop, face, foot, stump);
                            } else {
                                obstacles.insert_prop(prop, face);
                            }
                        } else if backdrops && name.starts_with("bsh_st") {
                            obstacles.insert_brush(face);
                        } else {
                            obstacles.insert(face, billboard.map(|(anchor, _)| anchor));
                        }
                    },
                );
            }
            if matches!(name.as_str(), "gan_au1e" | "lgt_au1b") {
                // The gantry frame and lamps have the opposite source winding.
                // Keep the paired nameplates as authored so both sides read correctly.
                triangle.swap(1, 2);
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

fn forest_trunks(
    name: &str,
    mask: &TextureMask,
    triangle: [StageVertex; 3],
    obstacles: &mut Obstacles,
) {
    // One triangle of each forest panel contains the bottom edge (v = 1).
    let mut edge = triangle.iter().filter(|vertex| vertex.uv.y > 0.999);
    let (Some(&a), Some(&b)) = (edge.next(), edge.next()) else {
        return;
    };
    let (a, b) = if a.uv.x < b.uv.x { (a, b) } else { (b, a) };
    let width = b.uv.x - a.uv.x;
    if width <= 0.0 {
        return;
    }
    // The forest backgrounds bake undergrowth and shaded gaps into opaque texels.
    // These column pairs mark the visible foreground trunks of those eight DDS.
    let columns: &[(u32, u32)] = match name {
        "tresh1ba" => &[
            (34, 39),
            (68, 74),
            (81, 86),
            (104, 108),
            (148, 154),
            (168, 175),
            (193, 198),
            (213, 217),
            (233, 238),
        ],
        "tresh1bb" => &[
            (14, 20),
            (43, 47),
            (62, 65),
            (88, 94),
            (116, 119),
            (144, 148),
            (188, 193),
            (231, 235),
            (252, 256),
        ],
        "tresh1bc" => &[
            (9, 13),
            (28, 31),
            (44, 49),
            (71, 78),
            (99, 105),
            (118, 122),
            (129, 135),
            (149, 155),
            (167, 171),
            (218, 223),
        ],
        "tresh1bd" => &[
            (17, 22),
            (36, 41),
            (54, 57),
            (66, 70),
            (87, 93),
            (109, 113),
            (128, 132),
            (140, 144),
            (219, 224),
        ],
        "tresh2ba" => &[
            (17, 21),
            (45, 49),
            (69, 75),
            (104, 109),
            (121, 124),
            (210, 214),
            (234, 237),
        ],
        "tresh2bb" => &[
            (6, 10),
            (23, 25),
            (55, 61),
            (101, 107),
            (121, 126),
            (152, 158),
            (180, 183),
            (188, 192),
            (211, 216),
            (225, 228),
        ],
        "tresh2bc" => &[
            (1, 6),
            (45, 49),
            (81, 85),
            (131, 136),
            (174, 178),
            (232, 236),
        ],
        "tresh2bf" => &[
            (28, 32),
            (55, 60),
            (72, 77),
            (89, 96),
            (106, 110),
            (153, 157),
            (179, 183),
            (196, 203),
            (224, 230),
        ],
        _ => &[],
    };
    let ranges = if columns.is_empty() {
        mask.trunk_runs(1.0, vec2(a.uv.x, b.uv.x))
    } else {
        columns.iter().map(|&(left, right)| left..right).collect()
    };
    let point = |u: f32| {
        a.position
            .lerp(b.position, ((u - a.uv.x) / width).clamp(0.0, 1.0))
    };
    let height = triangle
        .iter()
        .map(|vertex| vertex.position.y)
        .fold(f32::NEG_INFINITY, f32::max)
        - a.position.y.max(b.position.y);
    for run in ranges {
        let left = point(mask.u(run.start));
        let right = point(mask.u(run.end));
        let radius = left.xz().distance(right.xz()) * 0.5;
        if radius > 0.0 && height > 0.0 {
            obstacles.insert_trunk((left + right) * 0.5, height, radius);
        }
    }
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
