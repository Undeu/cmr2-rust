use std::{
    collections::BTreeSet,
    fmt,
    io::{self, Write},
};

use crate::{Result, field, u16_at, u32_at};

/// Typed error enum at Car SDK (`car.json` / `suspension.json` / C3D) I/O boundaries.
#[derive(Debug)]
#[allow(dead_code)]
pub(crate) enum CarSdkError {
    Io(io::Error),
    Json(serde_json::Error),
    NotFound(String),
    InvalidSpec(String),
}

impl fmt::Display for CarSdkError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(err) => write!(f, "{err}"),
            Self::Json(err) => write!(f, "{err}"),
            Self::NotFound(msg) | Self::InvalidSpec(msg) => f.write_str(msg),
        }
    }
}

impl std::error::Error for CarSdkError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Io(err) => Some(err),
            Self::Json(err) => Some(err),
            _ => None,
        }
    }
}

impl From<io::Error> for CarSdkError {
    fn from(err: io::Error) -> Self {
        Self::Io(err)
    }
}

impl From<serde_json::Error> for CarSdkError {
    fn from(err: serde_json::Error) -> Self {
        Self::Json(err)
    }
}

pub(super) const HEADER_SIZE: usize = 0x30;
pub(super) const NODE_SIZE: usize = 0x18c;
pub(super) const MESH_SIZE: usize = 0x120;
pub(super) const TRIANGLE_SIZE: usize = 0x4c;
pub(super) const VERTEX_SIZE: usize = 0x30;
pub(super) const EXHAUST_MATERIAL: &str = "echappement_origine";
pub(super) const IMPREZA_ENGINE_BAY_MATERIAL: &str = "impreza_engine_bay";
const EXHAUST: usize = usize::MAX;
const IMPREZA_ENGINE_BAY: usize = usize::MAX - 1;

#[derive(Debug)]
pub(super) struct Export {
    pub obj: Vec<u8>,
    pub textures: BTreeSet<String>,
    pub exhaust_texture: Option<&'static str>,
    pub parts: usize,
    pub vertices: usize,
    pub triangles: usize,
}

#[derive(Debug)]
pub(super) struct ParsedCarSubmesh {
    pub name: String,
    pub material: String,
    pub texture: String,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<u16>,
}

#[derive(Debug)]
pub(super) struct ParsedCarModel {
    pub submeshes: Vec<ParsedCarSubmesh>,
    pub textures: BTreeSet<String>,
}

#[derive(Debug)]
pub(super) struct CockpitSubmesh {
    pub texture: String,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub uvs: Vec<[f32; 2]>,
    pub indices: Vec<u16>,
}

#[derive(Debug)]
pub(super) struct CockpitNode {
    pub index: usize,
    pub parent: Option<usize>,
    pub origin: [f32; 3],
    pub submeshes: Vec<CockpitSubmesh>,
}

#[derive(Debug)]
pub(super) struct CockpitModel {
    pub nodes: Vec<CockpitNode>,
    pub textures: BTreeSet<String>,
    pub steering_wheel_node: Option<usize>,
}

struct Node {
    parent: Option<usize>,
    mesh: Option<usize>,
    transform: [[f64; 3]; 4],
    inherit_parent: bool,
}

#[derive(Clone, Copy)]
struct Vertex {
    position: [f64; 3],
    normal: [f64; 3],
    uv: [f64; 2],
}

fn recess_left_window_liner(vertices: &mut [Vertex], faces: &[[usize; 3]]) -> Result<()> {
    // The inner left window sticks out past the painted pillar at its base.
    // Move the shared lower corner inboard to keep the inner surface continuous.
    if faces.get(4..6) != Some(&[[35, 34, 33], [36, 35, 33]]) || faces.get(27) != Some(&[8, 5, 6]) {
        return Err("Doublure du montant avant gauche différente du modèle attendu".into());
    }
    vertices[35].position[1] += 0.008;
    Ok(())
}

fn remove_pillar_liners(
    vertices: &[Vertex],
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
    textures: &[String],
) -> Result<()> {
    // Four solid-black interior pillar triangles on ap2glidf (two on the rear
    // C-pillars and two on the front A-pillars) protrude through the painted
    // exterior pillars.
    let mut removed = 0usize;
    let mut write = 0usize;
    for read in 0..faces.len() {
        let face = faces[read];
        let is_inner_glass = textures
            .get(materials[read])
            .is_some_and(|name| name == "ap2glidf");
        let min_x = face
            .iter()
            .map(|&i| vertices[i].position[0])
            .fold(f64::INFINITY, f64::min);
        let max_x = face
            .iter()
            .map(|&i| vertices[i].position[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let min_abs_y = face
            .iter()
            .map(|&i| vertices[i].position[1].abs())
            .fold(f64::INFINITY, f64::min);
        let max_abs_y = face
            .iter()
            .map(|&i| vertices[i].position[1].abs())
            .fold(0.0_f64, f64::max);
        let is_rear_c_pillar = min_x < -1.50 && max_abs_y > 0.70;
        let is_front_a_pillar = min_x > 0.05 && max_x > 0.80 && min_abs_y > 0.50;
        if is_inner_glass && (is_rear_c_pillar || is_front_a_pillar) {
            removed += 1;
            continue;
        }
        faces[write] = face;
        materials[write] = materials[read];
        write += 1;
    }
    if removed != 4 {
        return Err("Triangles de montants C3D différents du modèle attendu".into());
    }
    faces.truncate(write);
    materials.truncate(write);
    Ok(())
}

fn adjust_headlamp_uvs(vertices: &mut [Vertex], faces: &[[usize; 3]]) -> Result<()> {
    if vertices.len() != 112
        || faces.get(56) != Some(&[92, 89, 90])
        || faces.get(59) != Some(&[97, 95, 93])
    {
        return Err("Optiques C3D différentes du modèle attendu".into());
    }
    // Pull the outer tips of the unlit headlamp UVs inside their painted lenses.
    vertices[92].uv = [1008.0 / 1024.0, 1.0 - 250.0 / 1024.0];
    vertices[97].uv = [897.0 / 1024.0, 1.0 - 320.0 / 1024.0];
    Ok(())
}

fn recess_rear_bumper_liner(vertices: &mut [Vertex], faces: &[[usize; 3]]) -> Result<()> {
    // The liner shares the outside skin's plane at the lip of both wheel arches.
    // Move its outer edge inboard to keep the two textures from competing.
    if vertices.len() != 68
        || faces.get(44..46) != Some(&[[59, 60, 58], [61, 60, 59]])
        || faces.get(50..52) != Some(&[[64, 65, 66], [67, 64, 66]])
    {
        return Err("Doublure du pare-chocs arrière différente du modèle attendu".into());
    }
    for index in [59, 60, 61, 64, 66, 67] {
        let lateral = &mut vertices[index].position[1];
        *lateral -= lateral.signum() * 0.006;
    }
    Ok(())
}

fn trim_undertray(vertices: &mut Vec<Vertex>, faces: &mut Vec<[usize; 3]>) -> Result<()> {
    // These six faces form the undertray of 206a1N. Check their topology before
    // applying the correction so a different model cannot receive it by mistake.
    let floor = [
        [194, 193, 192],
        [195, 194, 192],
        [196, 194, 195],
        [195, 197, 196],
        [198, 192, 193],
        [193, 199, 198],
    ];
    if vertices.len() != 200
        || faces.get(142..) != Some(&floor)
        || faces[..142].iter().flatten().any(|&index| index >= 192)
    {
        return Err("Fond plat de la 206 différent du modèle attendu".into());
    }

    let rear = vertices[198];
    let rear_axle = vertices[192];
    let front_axle = vertices[195];
    let front = vertices[197];
    // (x, half_width, optional exact z matching the carrosserie_08 ap2dbodf sill)
    let cross_sections: [(f64, f64, Option<f64>); 18] = [
        (-1.930, 0.270, None),
        (-1.820, 0.650, None),
        (-1.720, 0.878, None),
        (-1.660, 0.875, None),
        (-1.630, 0.605, None), // Rear wheel recess.
        (rear_axle.position[0], 0.605, None),
        (-0.958, 0.605, None),
        (-0.9576, 0.8822, Some(-0.5711)), // Welded to carrosserie_08 sill.
        (-0.5220, 0.8178, Some(-0.5754)),
        (0.4869, 0.8038, Some(-0.5937)),
        (0.8165, 0.8824, Some(-0.6004)),
        (0.8170, 0.540, None), // Front wheel and steering clearance.
        (front_axle.position[0], 0.550, None),
        (1.535, 0.550, None),
        (1.610, 0.860, None),
        (1.690, 0.874, None),
        (1.830, 0.720, None),
        (1.980, 0.310, None),
    ];
    // Inset lateral UVs slightly into the 100%-opaque band of ap2glodf so the
    // alpha-cutout pass never discards the sill edges.
    let uv_inset = 0.017;
    let side_uv = [vertices[193].uv[1] + uv_inset, rear_axle.uv[1] - uv_inset];
    faces.truncate(142);
    vertices.truncate(192);
    for (section, (x, half_width, exact_z)) in cross_sections.into_iter().enumerate() {
        let (start, end) = if x < rear_axle.position[0] {
            (rear, rear_axle)
        } else if x > front_axle.position[0] {
            (front_axle, front)
        } else {
            (rear_axle, front_axle)
        };
        let run = end.position[0] - start.position[0];
        let slope = (end.position[2] - start.position[2]) / run;
        let fraction = (x - start.position[0]) / run;
        let z = exact_z.unwrap_or_else(|| start.position[2] + slope * (x - start.position[0]));
        let u = start.uv[0] + fraction * (end.uv[0] - start.uv[0]);
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let v = side_uv[0] + (side_uv[1] - side_uv[0]) * ((y / 0.883 + 1.0) / 2.0);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
        }
    }
    Ok(())
}

fn trim_impreza_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [120, 119, 118],
        [119, 121, 118],
        [122, 119, 120],
        [120, 123, 122],
        [126, 125, 124],
        [127, 125, 126],
    ];
    if vertices.len() != 146 || faces.len() != 137 || faces.get(109..115) != Some(&floor) {
        return Err("Fond plat de l'Impreza différent du modèle attendu".into());
    }
    let floor_material = materials[109];
    if materials[109..115].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Impreza incohérents".into());
    }

    // Reference anchors from v118, v120, v123, v124 in C3D Z-up space:
    // (x, z, v) where raw UV v runs along X on the dark chassis silhouette of asidbodf.
    let anchors: [(f64, f64, f64); 4] = [
        (-1.9762, -0.3629, 0.3327),
        (-0.8553, -0.5552, 0.4577),
        (0.8613, -0.5584, 0.6492),
        (2.1475, -0.5582, 0.7927),
    ];
    let cross_sections: [(f64, f64); 14] = [
        (-1.9762, 0.68),
        (-1.74, 0.80),
        (-1.64, 0.55), // Rear wheel recess (tire inner edge ~0.59).
        (-1.26, 0.55),
        (-0.865, 0.55),
        (-0.8553, 0.874),
        (0.0, 0.859),
        (0.8613, 0.844),
        (0.865, 0.52), // Front wheel and steering clearance.
        (1.26, 0.52),
        (1.64, 0.52),
        (1.72, 0.80),
        (2.00, 0.76),
        (2.1475, 0.60),
    ];

    // Remove the 6 flat floor faces without shifting vertex indices used by 0..109 and 115..137.
    faces.drain(109..115);
    materials.drain(109..115);

    // Map u strictly inside the dark opaque chassis band of asidbodf (avoiding the white alpha border).
    let u_min = 0.045;
    let u_max = 0.165;
    let max_half_width = 0.874;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let (a, b) = if x <= anchors[1].0 {
            (anchors[0], anchors[1])
        } else if x <= anchors[2].0 {
            (anchors[1], anchors[2])
        } else {
            (anchors[2], anchors[3])
        };
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let fraction = (x - a.0) / run;
        let z = a.1 + slope * (x - a.0);
        let v = a.2 + fraction * (b.2 - a.2);
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let u = u_min + (u_max - u_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
    }
    Ok(())
}

fn remove_impreza_rear_inner_glass(
    vertices: &[Vertex],
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
    textures: &[String],
) -> Result<()> {
    let mut removed = 0usize;
    let mut write = 0usize;
    for read in 0..faces.len() {
        let face = faces[read];
        let is_inner_glass = textures
            .get(materials[read])
            .is_some_and(|name| name == "asiglidf");
        let max_x = face
            .iter()
            .map(|&i| vertices[i].position[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let min_z = face
            .iter()
            .map(|&i| vertices[i].position[2])
            .fold(f64::INFINITY, f64::min);
        if is_inner_glass && max_x < -0.90 && min_z > 0.25 {
            removed += 1;
            continue;
        }
        faces[write] = face;
        materials[write] = materials[read];
        write += 1;
    }
    if removed != 5 {
        return Err("Vitre arrière interne de l'Impreza différente du modèle attendu".into());
    }
    faces.truncate(write);
    materials.truncate(write);
    Ok(())
}

fn remap_impreza_engine_bay(
    vertices: &mut Vec<Vertex>,
    faces: &mut [[usize; 3]],
    materials: &mut [usize],
) -> Result<()> {
    if faces.get(4..6) != Some(&[[30, 29, 28], [29, 30, 31]]) {
        return Err("Baie moteur de l'Impreza différente du modèle attendu".into());
    }
    // parse_car_model writes (1.0 - v.uv[1]) as raw_v, so uv.y=1.0 maps to top (front/radiator)
    // and uv.y=0.0 maps to bottom (rear/firewall) of engine_bay.png.
    let base = vertices.len();
    let mut v30 = vertices[30];
    let mut v29 = vertices[29];
    let mut v28 = vertices[28];
    let mut v31 = vertices[31];
    v30.uv = [0.0, 0.0]; // rear, left (-Y in C3D)
    v28.uv = [1.0, 0.0]; // rear, right (+Y in C3D)
    v31.uv = [0.0, 1.0]; // front, left (-Y in C3D)
    v29.uv = [1.0, 1.0]; // front, right (+Y in C3D)
    vertices.extend([v30, v29, v28, v31]);
    faces[4] = [base, base + 1, base + 2];
    faces[5] = [base + 1, base, base + 3];
    materials[4] = IMPREZA_ENGINE_BAY;
    materials[5] = IMPREZA_ENGINE_BAY;
    Ok(())
}

pub(super) fn records(data: &[u8], start: usize, count: usize, size: usize) -> Result<&[u8]> {
    data.get(start..)
        .and_then(|tail| tail.get(..count.checked_mul(size)?))
        .ok_or_else(|| "Table C3D tronquée".into())
}

fn record_index(raw: u32, size: usize, count: usize) -> Result<Option<usize>> {
    if raw == u32::MAX {
        return Ok(None);
    }
    let offset = raw as usize;
    let index = offset / size;
    if !offset.is_multiple_of(size) || index >= count {
        return Err("Référence C3D hors de sa table".into());
    }
    Ok(Some(index))
}

fn read_node(data: &[u8], node_count: usize, mesh_count: usize) -> Result<Node> {
    let parent = record_index(u32_at(data, 0x08)?, NODE_SIZE, node_count)?;
    let mesh = record_index(u32_at(data, 0x0c)?, MESH_SIZE, mesh_count)?;
    let mut transform = [[0.0; 3]; 4];
    for (row, axis) in transform.iter_mut().enumerate() {
        for (column, component) in axis.iter_mut().enumerate() {
            let offset = 0x98 + row * 16 + column * 4;
            *component = f64::from(i32::from_le_bytes(field(data, offset)?)) / 65536.0;
        }
    }
    Ok(Node {
        parent,
        mesh,
        transform,
        inherit_parent: u32_at(data, 0x184)? != 0,
    })
}

fn transform_vertex(mut vector: [f64; 3], transforms: &[&Node], position: bool) -> [f64; 3] {
    for node in transforms {
        let [x, y, z, origin] = node.transform;
        vector = std::array::from_fn(|axis| {
            vector[0] * x[axis]
                + vector[1] * y[axis]
                + vector[2] * z[axis]
                + if position { origin[axis] } else { 0.0 }
        });
    }
    // Work in Z-up space for the undertray profile. OBJ output also converts
    // the handedness of the original car by reflecting the lateral axis.
    [vector[0], -vector[2], vector[1]]
}

fn vertex_vector(data: &[u8], start: usize) -> io::Result<[f64; 3]> {
    let mut vector = [0.0; 3];
    for (index, component) in vector.iter_mut().enumerate() {
        *component = f64::from(f32::from_le_bytes(field(data, start + index * 4)?));
    }
    Ok(vector)
}

pub(super) fn texture_names(data: &[u8]) -> Result<Vec<String>> {
    let mut material_offset = u32_at(data, 8)? as usize;
    let names_offset = u32_at(data, 12)? as usize;
    let count = u16_at(data, 0x24)? as usize;
    let mut names = Vec::with_capacity(count);
    for _ in 0..count {
        // Each material has a 16-byte header followed by 8 bytes per texture layer.
        let layers = u16_at(data, material_offset + 12)? as usize;
        if layers == 0 {
            return Err("Matériau C3D sans texture principale".into());
        }
        let name_index = u16_at(data, material_offset + 20)? as usize;
        let name = records(data, names_offset + name_index * 0x104, 1, 0x104)?;
        let path = std::str::from_utf8(name.split(|&byte| byte == 0).next().unwrap_or_default())?;
        let basename = path.rsplit(['\\', '/']).next().unwrap_or_default();
        let stem = basename.split('.').next().unwrap_or_default();
        if stem.is_empty()
            || !stem
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'_' | b'(' | b')'))
        {
            return Err("Nom de texture C3D invalide".into());
        }
        names.push(stem.to_ascii_lowercase());
        material_offset += 16 + layers * 8;
    }
    Ok(names)
}

struct C3dModel<'a> {
    nodes: Vec<Node>,
    all_meshes: &'a [u8],
    all_triangles: &'a [u8],
    all_vertices: &'a [u8],
    textures: Vec<String>,
}

impl<'a> C3dModel<'a> {
    fn parse(data: &'a [u8]) -> Result<Self> {
        if field::<4>(data, 0)? != *b"PP_F" {
            return Err("Signature du modèle C3D invalide".into());
        }
        // This model has no stage objects, sectors or portals between meshes and faces.
        if u16_at(data, 0x1c)? != 0 || u16_at(data, 0x1e)? != 0 || u16_at(data, 0x28)? != 0 {
            return Err("Disposition du modèle C3D non prise en charge".into());
        }
        let node_count = u16_at(data, 0x18)? as usize;
        let mesh_count = u16_at(data, 0x1a)? as usize;
        let all_nodes = records(data, HEADER_SIZE, node_count, NODE_SIZE)?;
        let all_meshes = records(data, HEADER_SIZE + all_nodes.len(), mesh_count, MESH_SIZE)?;
        let triangle_start = HEADER_SIZE + all_nodes.len() + all_meshes.len();
        let all_triangles = records(
            data,
            triangle_start,
            u32_at(data, 0x20)? as usize,
            TRIANGLE_SIZE,
        )?;
        let all_vertices = records(
            data,
            triangle_start + all_triangles.len(),
            u32_at(data, 0x14)? as usize,
            VERTEX_SIZE,
        )?;
        let nodes = all_nodes
            .chunks_exact(NODE_SIZE)
            .map(|node| read_node(node, node_count, mesh_count))
            .collect::<Result<Vec<_>>>()?;
        let textures = texture_names(data)?;
        Ok(Self {
            nodes,
            all_meshes,
            all_triangles,
            all_vertices,
            textures,
        })
    }

    fn node_transforms(&self, index: usize) -> Result<Vec<&Node>> {
        let mut transforms = Vec::new();
        let mut next = Some(index);
        for _ in 0..self.nodes.len() {
            let Some(current) = next else {
                break;
            };
            let node = &self.nodes[current];
            if !node.inherit_parent {
                transforms.push(node);
            }
            next = node.parent;
        }
        if next.is_some() {
            return Err("Cycle dans la hiérarchie C3D".into());
        }
        Ok(transforms)
    }

    fn mesh_slices(&self, mesh_index: usize) -> Result<(&'a [u8], &'a [u8], usize, usize)> {
        let mesh = records(self.all_meshes, mesh_index * MESH_SIZE, 1, MESH_SIZE)?;
        if mesh[0x113] != 1 {
            return Err("Nombre de niveaux de détail C3D non pris en charge".into());
        }
        let vertex_count = u32_at(mesh, 0x10)? as usize;
        let triangle_count = u32_at(mesh, 0x28)? as usize;
        let vertices = records(
            self.all_vertices,
            u32_at(mesh, 0x0c)? as usize,
            vertex_count,
            VERTEX_SIZE,
        )?;
        let triangles = records(
            self.all_triangles,
            u32_at(mesh, 0x24)? as usize,
            triangle_count,
            TRIANGLE_SIZE,
        )?;
        Ok((vertices, triangles, vertex_count, triangle_count))
    }
}

struct PreparedCarPart {
    name: String,
    vertices: Vec<Vertex>,
    faces: Vec<[usize; 3]>,
    materials: Vec<usize>,
}

fn prepare_car_parts(
    data: &[u8],
    wheel_nodes: [usize; 4],
    hidden_nodes: &[usize],
    road: bool,
    exhaust_model: Option<&str>,
) -> Result<(Vec<String>, Vec<PreparedCarPart>, BTreeSet<String>, Option<&'static str>)> {
    let model = C3dModel::parse(data)?;
    let exhaust_tip: Option<(&'static str, usize, &[[usize; 3]])> = match exhaust_model {
        Some("206a1") => Some(("ap2dbodf", 72, &[[110, 109, 108], [108, 111, 110]])),
        Some("mina1") => Some(("amcdbodf", 176, &[[208, 207, 206]])),
        Some("stra1") => Some(("alsdbodf", 145, &[[186, 185, 184], [189, 188, 187]])),
        Some("suba1") => Some(("asidbodf", 81, &[[111, 110, 109]])),
        _ => None,
    };
    let is_road_206 = road && exhaust_model == Some("206a1");
    let is_suba1 = exhaust_model == Some("suba1");

    let mut used_textures = BTreeSet::new();
    let mut exhaust_texture = None;
    let mut parts = Vec::new();

    for (index, node) in model.nodes.iter().enumerate() {
        let Some(mesh_index) = node.mesh else {
            continue;
        };
        let (vertices, triangles, vertex_count, triangle_count) = model.mesh_slices(mesh_index)?;
        let transforms = model.node_transforms(index)?;

        let name = match wheel_nodes.iter().position(|&wheel| wheel == index) {
            Some(wheel) => format!("roue_{}", wheel + 1),
            None => format!("carrosserie_{index:02}"),
        };
        let mut mesh_vertices = Vec::with_capacity(vertex_count);
        for vertex in vertices.chunks_exact(VERTEX_SIZE) {
            let position = transform_vertex(vertex_vector(vertex, 0)?, &transforms, true);
            let normal = transform_vertex(vertex_vector(vertex, 12)?, &transforms, false);
            if position
                .into_iter()
                .chain(normal)
                .any(|value| !value.is_finite())
            {
                return Err("Sommet C3D non fini".into());
            }
            let u = f32::from_le_bytes(field(vertex, 0x20)?);
            let v = f32::from_le_bytes(field(vertex, 0x24)?);
            mesh_vertices.push(Vertex {
                position,
                normal,
                uv: [f64::from(u), 1.0 - f64::from(v)],
            });
        }
        let mut faces = Vec::with_capacity(triangle_count);
        let mut materials = Vec::with_capacity(triangle_count);
        for triangle in triangles.chunks_exact(TRIANGLE_SIZE) {
            let [a, b, c] = [0x40, 0x42, 0x44].map(|offset| u16_at(triangle, offset));
            let indices = [a? as usize, b? as usize, c? as usize];
            if indices.iter().any(|&index| index >= vertex_count) {
                return Err("Indice de sommet C3D hors limites".into());
            }
            faces.push(indices);
            materials.push(u32_at(triangle, 4)? as usize);
        }
        if is_road_206 && index == 7 {
            recess_left_window_liner(&mut mesh_vertices, &faces)?;
            remove_pillar_liners(&mesh_vertices, &mut faces, &mut materials, &model.textures)?;
        }
        if is_road_206 && index == 8 {
            let floor_material = *materials.get(142).ok_or("Fond plat C3D absent")?;
            if materials[142..].iter().any(|&id| id != floor_material) {
                return Err("Matériaux du fond plat C3D incohérents".into());
            }
            trim_undertray(&mut mesh_vertices, &mut faces)?;
            materials.resize(faces.len(), floor_material);
        }
        if is_road_206 && index == 10 {
            recess_rear_bumper_liner(&mut mesh_vertices, &faces)?;
        }
        if is_road_206 && index == 5 {
            adjust_headlamp_uvs(&mut mesh_vertices, &faces)?;
        }
        if is_suba1 && index == 7 {
            remove_impreza_rear_inner_glass(
                &mesh_vertices,
                &mut faces,
                &mut materials,
                &model.textures,
            )?;
        }
        if is_suba1 && index == 8 {
            trim_impreza_undertray(&mut mesh_vertices, &mut faces, &mut materials)?;
        }
        if is_suba1 && index == 14 {
            remap_impreza_engine_bay(&mut mesh_vertices, &mut faces, &mut materials)?;
        }
        if hidden_nodes.contains(&index) {
            // The body atlas already includes the unlit headlights, taillights
            // and repeaters. The separate light overlays are for lit states.
            continue;
        }
        if index == 5
            && let Some((texture, first_face, tip_faces)) = exhaust_tip
        {
            // Only the exhaust tips use the body atlas's alpha.
            let range = first_face..first_face + tip_faces.len();
            if faces.get(range.clone()) != Some(tip_faces)
                || materials[range.clone()]
                    .iter()
                    .any(|&id| model.textures.get(id).map(String::as_str) != Some(texture))
            {
                return Err("Embout d’échappement C3D différent du modèle attendu".into());
            }
            materials[range].fill(EXHAUST);
            used_textures.insert(texture.to_owned());
            exhaust_texture = Some(texture);
        }
        for &material in &materials {
            if material != EXHAUST && material != IMPREZA_ENGINE_BAY {
                let texture = model
                    .textures
                    .get(material)
                    .ok_or("Indice de matériau C3D hors limites")?;
                used_textures.insert(texture.clone());
            }
        }
        parts.push(PreparedCarPart {
            name,
            vertices: mesh_vertices,
            faces,
            materials,
        });
    }
    Ok((model.textures, parts, used_textures, exhaust_texture))
}

pub(super) fn parse_car_model(
    data: &[u8],
    wheel_nodes: [usize; 4],
    hidden_nodes: &[usize],
    road: bool,
    exhaust_model: Option<&str>,
) -> Result<ParsedCarModel> {
    let (textures, parts, used_textures, exhaust_texture) =
        prepare_car_parts(data, wheel_nodes, hidden_nodes, road, exhaust_model)?;
    let mut submeshes = Vec::new();
    for part in parts {
        let mut by_material: std::collections::BTreeMap<usize, Vec<[usize; 3]>> =
            std::collections::BTreeMap::new();
        for (indices, material) in part.faces.into_iter().zip(part.materials) {
            // Match OBJ face winding `f a c b`.
            by_material
                .entry(material)
                .or_default()
                .push([indices[0], indices[2], indices[1]]);
        }
        for (material, faces) in by_material {
            let (mat_name, tex_file) = match material {
                EXHAUST => (
                    EXHAUST_MATERIAL.to_owned(),
                    exhaust_texture
                        .map(|t| format!("{t}.dds"))
                        .unwrap_or_default(),
                ),
                IMPREZA_ENGINE_BAY => (
                    IMPREZA_ENGINE_BAY_MATERIAL.to_owned(),
                    "engine_bay.png".to_owned(),
                ),
                idx => {
                    let tex = textures
                        .get(idx)
                        .ok_or("Indice de matériau C3D hors limites")?;
                    (tex.clone(), format!("{tex}.dds"))
                }
            };
            let mut remap: std::collections::HashMap<usize, u16> =
                std::collections::HashMap::new();
            let mut positions = Vec::new();
            let mut normals = Vec::new();
            let mut uvs = Vec::new();
            let mut indices = Vec::with_capacity(faces.len() * 3);
            for tri in faces {
                for old in tri {
                    let new_idx = match remap.get(&old) {
                        Some(&idx) => idx,
                        None => {
                            let idx = u16::try_from(positions.len())
                                .map_err(|_| "Sous-maillage C3D trop grand")?;
                            let v = part.vertices[old];
                            // OBJ writes (x, -y, z) and car_parts(legacy_axes=true) maps (ox, oy, oz) -> (oy, oz, ox)
                            // which yields (-y, z, x) in Rust car space (+X left, +Y up, +Z forward).
                            positions.push([
                                (-v.position[1]) as f32,
                                v.position[2] as f32,
                                v.position[0] as f32,
                            ]);
                            let n = [
                                (-v.normal[1]) as f32,
                                v.normal[2] as f32,
                                v.normal[0] as f32,
                            ];
                            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
                            let n = if len > 0.0 {
                                [n[0] / len, n[1] / len, n[2] / len]
                            } else {
                                [0.0, 0.0, 0.0]
                            };
                            normals.push(n);
                            // OBJ writes vt u (1 - raw_v) and car_parts flips V back via (1 - vt.v) = raw_v.
                            uvs.push([v.uv[0] as f32, (1.0 - v.uv[1]) as f32]);
                            remap.insert(old, idx);
                            idx
                        }
                    };
                    indices.push(new_idx);
                }
            }
            submeshes.push(ParsedCarSubmesh {
                name: part.name.clone(),
                material: mat_name,
                texture: tex_file,
                positions,
                normals,
                uvs,
                indices,
            });
        }
    }
    Ok(ParsedCarModel {
        submeshes,
        textures: used_textures,
    })
}

pub(super) fn export_206(data: &[u8], mtl_name: &str) -> Result<Export> {
    export_model(data, mtl_name, [1, 2, 3, 4], &[13], true, Some("206a1"))
}

#[cfg(test)]
pub(super) fn export_preview_206(data: &[u8]) -> Result<Export> {
    export_model(data, "peugeot-206.mtl", [1, 2, 3, 4], &[13], false, None)
}

pub(super) fn export_model(
    data: &[u8],
    mtl_name: &str,
    wheel_nodes: [usize; 4],
    hidden_nodes: &[usize],
    road: bool,
    exhaust_model: Option<&str>,
) -> Result<Export> {
    let (textures, parts, used_textures, exhaust_texture) =
        prepare_car_parts(data, wheel_nodes, hidden_nodes, road, exhaust_model)?;
    let mut export = Export {
        obj: Vec::new(),
        textures: used_textures,
        exhaust_texture,
        parts: 0,
        vertices: 0,
        triangles: 0,
    };
    if mtl_name.ends_with("peugeot-206.mtl") {
        writeln!(export.obj, "# Peugeot 206 - 206a1N.c3d, axe vertical Z")?;
    } else {
        writeln!(export.obj, "# Modele C3D, axe vertical Z")?;
    }
    writeln!(export.obj, "mtllib {mtl_name}")?;

    for part in parts {
        writeln!(export.obj, "o {}", part.name)?;
        for vertex in &part.vertices {
            let [x, y, z] = vertex.position;
            let [nx, ny, nz] = vertex.normal;
            let [u, v] = vertex.uv;
            writeln!(export.obj, "v {x} {} {z}", -y)?;
            writeln!(export.obj, "vt {u} {v}")?;
            writeln!(export.obj, "vn {nx} {} {nz}", -ny)?;
        }
        export.triangles += part.faces.len();
        let mut active_material = None;
        for (indices, material) in part.faces.into_iter().zip(part.materials) {
            if active_material != Some(material) {
                let name = match material {
                    EXHAUST => EXHAUST_MATERIAL,
                    IMPREZA_ENGINE_BAY => IMPREZA_ENGINE_BAY_MATERIAL,
                    index => textures
                        .get(index)
                        .ok_or("Indice de matériau C3D hors limites")?
                        .as_str(),
                };
                writeln!(export.obj, "usemtl {name}")?;
                active_material = Some(material);
            }
            let [a, b, c] = indices.map(|index| index + export.vertices + 1);
            writeln!(export.obj, "f {a}/{a}/{a} {c}/{c}/{c} {b}/{b}/{b}")?;
        }
        export.parts += 1;
        export.vertices += part.vertices.len();
    }
    Ok(export)
}

pub(super) fn parse_cockpit(data: &[u8]) -> Result<CockpitModel> {
    let model = C3dModel::parse(data)?;
    let node_count = model.nodes.len();
    let mut used_textures = BTreeSet::new();
    let mut cockpit_nodes = Vec::with_capacity(node_count);
    let mut child_counts = vec![0usize; node_count];
    for node in &model.nodes {
        if let Some(parent) = node.parent {
            child_counts[parent] += 1;
        }
    }

    let mut steering_wheel_node = None;
    for (index, node) in model.nodes.iter().enumerate() {
        let transforms = model.node_transforms(index)?;

        // Convert C3D vertex directly to Rust car space:
        // car.rs OBJ writes (v[0], v[2], v[1]) and graphics.rs legacy_axes maps (x, y, z) -> (y, z, x)
        // which yields (v[2], v[1], v[0]): +X = left, +Y = up, +Z = forward.
        let to_car_space = |v: [f64; 3]| -> [f32; 3] { [v[2] as f32, v[1] as f32, v[0] as f32] };
        let origin_c3d = transform_vertex([0.0, 0.0, 0.0], &transforms, true);
        // transform_vertex returns [v[0], -v[2], v[1]], so v[2] = -origin_c3d[1], v[1] = origin_c3d[2], v[0] = origin_c3d[0]
        let origin = [
            (-origin_c3d[1]) as f32,
            origin_c3d[2] as f32,
            origin_c3d[0] as f32,
        ];

        let mut submeshes = Vec::new();
        let mut total_tris = 0usize;
        if let Some(mesh_index) = node.mesh {
            let (vertices, triangles, vertex_count, triangle_count) =
                model.mesh_slices(mesh_index)?;
            total_tris = triangle_count;

            let mut mesh_vertices = Vec::with_capacity(vertex_count);
            for vertex in vertices.chunks_exact(VERTEX_SIZE) {
                let pos_zup = transform_vertex(vertex_vector(vertex, 0)?, &transforms, true);
                let norm_zup = transform_vertex(vertex_vector(vertex, 12)?, &transforms, false);
                if pos_zup
                    .into_iter()
                    .chain(norm_zup)
                    .any(|value| !value.is_finite())
                {
                    return Err("Sommet C3D du cockpit non fini".into());
                }
                let u = f32::from_le_bytes(field(vertex, 0x20)?);
                let v = f32::from_le_bytes(field(vertex, 0x24)?);
                // pos_zup = [v[0], -v[2], v[1]] -> car space = [v[2], v[1], v[0]] = [-pos_zup[1], pos_zup[2], pos_zup[0]]
                mesh_vertices.push((
                    to_car_space([pos_zup[0], pos_zup[2], -pos_zup[1]]),
                    to_car_space([norm_zup[0], norm_zup[2], -norm_zup[1]]),
                    [u, v],
                ));
            }

            let mut by_material: std::collections::BTreeMap<usize, Vec<[usize; 3]>> =
                std::collections::BTreeMap::new();
            for triangle in triangles.chunks_exact(TRIANGLE_SIZE) {
                let [a, b, c] = [0x40, 0x42, 0x44].map(|offset| u16_at(triangle, offset));
                let indices = [a? as usize, c? as usize, b? as usize];
                if indices.iter().any(|&idx| idx >= vertex_count) {
                    return Err("Indice de sommet C3D du cockpit hors limites".into());
                }
                let mat = u32_at(triangle, 4)? as usize;
                by_material.entry(mat).or_default().push(indices);
            }

            for (mat_idx, faces) in by_material {
                let texture = model
                    .textures
                    .get(mat_idx)
                    .ok_or("Indice de matériau C3D du cockpit hors limites")?
                    .clone();
                used_textures.insert(texture.clone());
                let mut remap: std::collections::HashMap<usize, u16> =
                    std::collections::HashMap::new();
                let mut positions = Vec::new();
                let mut normals = Vec::new();
                let mut uvs = Vec::new();
                let mut indices = Vec::with_capacity(faces.len() * 3);
                for tri in faces {
                    for old in tri {
                        let new_idx = match remap.get(&old) {
                            Some(&idx) => idx,
                            None => {
                                let idx = u16::try_from(positions.len())
                                    .map_err(|_| "Sous-maillage cockpit trop grand")?;
                                let (p, n, uv) = mesh_vertices[old];
                                positions.push(p);
                                normals.push(n);
                                uvs.push(uv);
                                remap.insert(old, idx);
                                idx
                            }
                        };
                        indices.push(new_idx);
                    }
                }
                submeshes.push(CockpitSubmesh {
                    texture,
                    positions,
                    normals,
                    uvs,
                    indices,
                });
            }
        }

        if steering_wheel_node.is_none()
            && node.parent == Some(0)
            && child_counts[index] == 2
            && total_tris > 100
        {
            steering_wheel_node = Some(index);
        }

        cockpit_nodes.push(CockpitNode {
            index,
            parent: node.parent,
            origin,
            submeshes,
        });
    }

    Ok(CockpitModel {
        nodes: cockpit_nodes,
        textures: used_textures,
        steering_wheel_node,
    })
}

#[cfg(test)]
pub(crate) fn build_synthetic_c3d(
    nodes: &[(Option<usize>, Option<usize>, [f64; 3])],
    meshes: &[(&[([f32; 3], [f32; 3], [f32; 2])], &[([u16; 3], u32)])],
    texture_stems: &[&str],
) -> Vec<u8> {
    let total_tris: usize = meshes.iter().map(|(_, t)| t.len()).sum();
    let total_verts: usize = meshes.iter().map(|(v, _)| v.len()).sum();
    let nodes_start = HEADER_SIZE;
    let meshes_start = nodes_start + nodes.len() * NODE_SIZE;
    let tris_start = meshes_start + meshes.len() * MESH_SIZE;
    let verts_start = tris_start + total_tris * TRIANGLE_SIZE;
    let mats_start = verts_start + total_verts * VERTEX_SIZE;
    let names_start = mats_start + texture_stems.len() * 24;
    let total_len = names_start + texture_stems.len() * 0x104;
    let mut buf = vec![0u8; total_len];
    buf[0..4].copy_from_slice(b"PP_F");
    buf[8..12].copy_from_slice(&(mats_start as u32).to_le_bytes());
    buf[12..16].copy_from_slice(&(names_start as u32).to_le_bytes());
    buf[0x14..0x18].copy_from_slice(&(total_verts as u32).to_le_bytes());
    buf[0x18..0x1a].copy_from_slice(&(nodes.len() as u16).to_le_bytes());
    buf[0x1a..0x1c].copy_from_slice(&(meshes.len() as u16).to_le_bytes());
    buf[0x20..0x24].copy_from_slice(&(total_tris as u32).to_le_bytes());
    buf[0x24..0x26].copy_from_slice(&(texture_stems.len() as u16).to_le_bytes());

    for (i, &(parent, mesh, origin)) in nodes.iter().enumerate() {
        let base = nodes_start + i * NODE_SIZE;
        let p_raw = parent.map_or(u32::MAX, |p| (p * NODE_SIZE) as u32);
        let m_raw = mesh.map_or(u32::MAX, |m| (m * MESH_SIZE) as u32);
        buf[base + 0x08..base + 0x0c].copy_from_slice(&p_raw.to_le_bytes());
        buf[base + 0x0c..base + 0x10].copy_from_slice(&m_raw.to_le_bytes());
        let basis = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            origin,
        ];
        for (row, axis) in basis.into_iter().enumerate() {
            for (col, val) in axis.into_iter().enumerate() {
                let off = base + 0x98 + row * 16 + col * 4;
                let fixed = (val * 65536.0).round() as i32;
                buf[off..off + 4].copy_from_slice(&fixed.to_le_bytes());
            }
        }
    }

    let mut vert_byte_off = 0usize;
    let mut tri_byte_off = 0usize;
    for (m_idx, &(verts, tris)) in meshes.iter().enumerate() {
        let mbase = meshes_start + m_idx * MESH_SIZE;
        buf[mbase + 0x0c..mbase + 0x10].copy_from_slice(&(vert_byte_off as u32).to_le_bytes());
        buf[mbase + 0x10..mbase + 0x14].copy_from_slice(&(verts.len() as u32).to_le_bytes());
        buf[mbase + 0x24..mbase + 0x28].copy_from_slice(&(tri_byte_off as u32).to_le_bytes());
        buf[mbase + 0x28..mbase + 0x2c].copy_from_slice(&(tris.len() as u32).to_le_bytes());
        buf[mbase + 0x113] = 1;

        for (p, n, uv) in verts {
            let vbase = verts_start + vert_byte_off;
            for k in 0..3 {
                buf[vbase + k * 4..vbase + k * 4 + 4].copy_from_slice(&p[k].to_le_bytes());
                buf[vbase + 12 + k * 4..vbase + 12 + k * 4 + 4]
                    .copy_from_slice(&n[k].to_le_bytes());
            }
            buf[vbase + 0x20..vbase + 0x24].copy_from_slice(&uv[0].to_le_bytes());
            buf[vbase + 0x24..vbase + 0x28].copy_from_slice(&uv[1].to_le_bytes());
            vert_byte_off += VERTEX_SIZE;
        }
        for &(tri, mat) in tris {
            let tbase = tris_start + tri_byte_off;
            buf[tbase + 4..tbase + 8].copy_from_slice(&mat.to_le_bytes());
            buf[tbase + 0x40..tbase + 0x42].copy_from_slice(&tri[0].to_le_bytes());
            buf[tbase + 0x42..tbase + 0x44].copy_from_slice(&tri[1].to_le_bytes());
            buf[tbase + 0x44..tbase + 0x46].copy_from_slice(&tri[2].to_le_bytes());
            tri_byte_off += TRIANGLE_SIZE;
        }
    }

    for (i, stem) in texture_stems.iter().enumerate() {
        let mbase = mats_start + i * 24;
        buf[mbase + 12..mbase + 14].copy_from_slice(&1u16.to_le_bytes());
        buf[mbase + 20..mbase + 22].copy_from_slice(&(i as u16).to_le_bytes());
        let nbase = names_start + i * 0x104;
        let full = format!("{stem}.dds");
        buf[nbase..nbase + full.len()].copy_from_slice(full.as_bytes());
    }
    buf
}

#[cfg(test)]
mod cockpit_tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn c3d_parse_valid_minimal_and_rejects_corrupt_buffers() -> Result<()> {
        let verts = [
            ([1.0, 2.0, 3.0], [0.0, 1.0, 0.0], [0.25, 0.75]),
            ([2.0, 2.0, 3.0], [0.0, 1.0, 0.0], [0.5, 0.75]),
            ([1.0, 3.0, 3.0], [0.0, 1.0, 0.0], [0.25, 0.5]),
        ];
        let tris = [([0, 1, 2], 0)];
        let valid = build_synthetic_c3d(
            &[(None, Some(0), [0.5, 0.0, 0.0])],
            &[(&verts, &tris)],
            &["test_tex"],
        );
        let parsed = C3dModel::parse(&valid)?;
        assert_eq!(parsed.nodes.len(), 1);
        assert_eq!(parsed.textures, vec!["test_tex"]);

        // Invalid signature
        let mut bad_sig = valid.clone();
        bad_sig[0..4].copy_from_slice(b"NOPE");
        assert!(C3dModel::parse(&bad_sig).is_err());

        // Non-zero stage object count
        let mut stage_obj = valid.clone();
        stage_obj[0x1c..0x1e].copy_from_slice(&1u16.to_le_bytes());
        assert!(C3dModel::parse(&stage_obj).is_err());

        // Truncated buffer
        assert!(C3dModel::parse(&valid[..HEADER_SIZE]).is_err());

        // Cyclic parent hierarchy
        let mut cyclic = valid.clone();
        cyclic[HEADER_SIZE + 0x08..HEADER_SIZE + 0x0c].copy_from_slice(&0u32.to_le_bytes());
        let cyclic_model = C3dModel::parse(&cyclic)?;
        assert!(cyclic_model.node_transforms(0).is_err());

        // Unsupported LOD != 1
        let mut bad_lod = valid.clone();
        bad_lod[HEADER_SIZE + NODE_SIZE + 0x113] = 2;
        let bad_lod_model = C3dModel::parse(&bad_lod)?;
        assert!(bad_lod_model.mesh_slices(0).is_err());

        Ok(())
    }

    #[test]
    fn export_model_and_parse_cockpit_work_on_synthetic_ppf() -> Result<()> {
        let verts = [
            ([1.0, 2.0, 3.0], [0.0, 1.0, 0.0], [0.25, 0.75]),
            ([2.0, 2.0, 3.0], [0.0, 1.0, 0.0], [0.5, 0.75]),
            ([1.0, 3.0, 3.0], [0.0, 1.0, 0.0], [0.25, 0.5]),
        ];
        let tris = [([0, 1, 2], 0)];
        // 8 nodes so index 5 and 7 exist; road=true with exhaust_model=None must NOT trigger 206 patches.
        let nodes = [
            (None, None, [0.0, 0.0, 0.0]),
            (Some(0), Some(0), [0.0, 0.0, 0.0]),
            (Some(0), Some(0), [0.0, 0.0, 0.0]),
            (Some(0), Some(0), [0.0, 0.0, 0.0]),
            (Some(0), Some(0), [0.0, 0.0, 0.0]),
            (Some(0), Some(0), [0.0, 0.0, 0.0]),
            (Some(0), None, [0.0, 0.0, 0.0]),
            (Some(0), Some(0), [0.0, 0.0, 0.0]),
        ];
        let buf = build_synthetic_c3d(&nodes, &[(&verts, &tris)], &["body_tex"]);
        let exp = export_model(&buf, "test.mtl", [1, 2, 3, 4], &[], true, None)?;
        assert_eq!(exp.parts, 6);
        assert_eq!(exp.triangles, 6);
        assert!(exp.textures.contains("body_tex"));

        let parsed = parse_car_model(&buf, [1, 2, 3, 4], &[], true, None)?;
        assert_eq!(parsed.submeshes.len(), 6);
        assert_eq!(parsed.submeshes[0].name, "roue_1");
        assert_eq!(parsed.submeshes[0].positions[0], [3.0, 2.0, 1.0]);
        assert_eq!(parsed.submeshes[0].uvs[0], [0.25, 0.75]);

        let cockpit = parse_cockpit(&buf)?;
        assert_eq!(cockpit.nodes.len(), 8);
        assert!(cockpit.textures.contains("body_tex"));
        Ok(())
    }

    #[test]
    fn repo_car_packages_mini_and_stratos_are_complete_and_consistent() -> Result<()> {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        for (id, expect_sound_bank) in [("mini", false), ("stratos", true)] {
            let dir = root.join("cars").join(id);
            let car_json_path = dir.join("car.json");
            let susp_json_path = dir.join("suspension.json");
            assert!(car_json_path.is_file(), "{id}: car.json manquant");
            assert!(susp_json_path.is_file(), "{id}: suspension.json manquant");
            assert!(dir.join("EPURE.md").is_file(), "{id}: EPURE.md manquant");

            let car_doc: serde_json::Value =
                serde_json::from_str(&std::fs::read_to_string(&car_json_path)?)?;
            assert_eq!(car_doc["version"], 1, "{id}: version != 1");
            assert!(
                car_doc["name"]
                    .as_str()
                    .is_some_and(|s| !s.trim().is_empty()),
                "{id}: nom vide"
            );
            // Canonical wheel order [AVG, AVD, ARG, ARD]: 4 distinct wheel node indices
            let wheels = car_doc["model"]["wheels"]
                .as_array()
                .expect("installed car wheels array");
            assert_eq!(wheels.len(), 4, "{id}: 4 roues attendues");
            let unique: std::collections::HashSet<u64> =
                wheels.iter().filter_map(|v| v.as_u64()).collect();
            assert_eq!(unique.len(), 4, "{id}: indices de roues en double");

            // Suspension JSON parses cleanly
            let susp_doc: serde_json::Value =
                serde_json::from_str(&std::fs::read_to_string(&susp_json_path)?)?;
            assert!(susp_doc["steering"].is_object(), "{id}: steering manquant");
            assert!(susp_doc["front"].is_object(), "{id}: front manquant");
            assert!(susp_doc["rear"].is_object(), "{id}: rear manquant");

            if expect_sound_bank {
                let sound_dir = dir.join("sound");
                let bank_path = sound_dir.join("bank.json");
                assert!(bank_path.is_file(), "{id}: sound/bank.json manquant");
                let bank: serde_json::Value =
                    serde_json::from_str(&std::fs::read_to_string(&bank_path)?)?;
                assert!(
                    bank["mode"].as_str().is_some_and(|s| !s.is_empty()),
                    "{id}: sound/bank.json sans mode"
                );
                let mut wav_count = 0usize;
                for entry in std::fs::read_dir(&sound_dir)? {
                    let path = entry?.path();
                    if path.extension().and_then(|e| e.to_str()) == Some("wav") {
                        let bytes = std::fs::read(&path)?;
                        assert!(
                            bytes.starts_with(b"RIFF"),
                            "{id}: WAV {} sans en-tête RIFF",
                            path.display()
                        );
                        wav_count += 1;
                    }
                }
                assert!(wav_count >= 6, "{id}: trop peu de WAV dans sound/ ({wav_count})");
            }
        }
        Ok(())
    }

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
    #[ignore = "requiert l’installation PC"]
    fn installed_cockpits_load_with_textures_and_steering_wheel() -> Result<()> {
        let game = installed_game();
        for (stem, expect_lhd) in [("206a5", true), ("mina5", false), ("stra5", true)] {
            let model_bytes = crate::decode(&game.join("Game/Cars").join(format!("{stem}.c3d")))?;
            let cockpit = parse_cockpit(&model_bytes)?;
            let archive_bytes =
                crate::decode(&game.join("Game/Cars").join(format!("{stem}.bfl")))?;
            let entries = crate::archive(&archive_bytes)?;

            assert!(!cockpit.nodes.is_empty(), "{stem}: aucun nœud");
            assert!(!cockpit.textures.is_empty(), "{stem}: aucune texture");
            for tex in &cockpit.textures {
                let expected = format!("{tex}.dds");
                assert!(
                    entries
                        .iter()
                        .any(|(name, _)| name.eq_ignore_ascii_case(&expected)),
                    "{stem}: texture {expected} absente du BFL"
                );
            }
            let wheel_idx = cockpit
                .steering_wheel_node
                .expect("nœud volant introuvable");
            let hand_count = cockpit
                .nodes
                .iter()
                .filter(|n| n.parent == Some(wheel_idx))
                .count();
            assert_eq!(hand_count, 2, "{stem}: deux mains attendues sur le volant");

            let wheel_origin = cockpit.nodes[wheel_idx].origin;
            if expect_lhd {
                assert!(
                    wheel_origin[0] > 0.15,
                    "{stem}: volant attendu à gauche (+X), trouvé {:?}",
                    wheel_origin
                );
            } else {
                assert!(
                    wheel_origin[0] < -0.15,
                    "{stem}: volant attendu à droite (-X), trouvé {:?}",
                    wheel_origin
                );
            }
        }
        Ok(())
    }
}
