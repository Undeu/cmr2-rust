use std::{
    collections::BTreeSet,
    io::{self, Write},
};

use crate::{Result, field, u16_at, u32_at};

pub(super) const HEADER_SIZE: usize = 0x30;
const NODE_SIZE: usize = 0x18c;
pub(super) const MESH_SIZE: usize = 0x120;
pub(super) const TRIANGLE_SIZE: usize = 0x4c;
pub(super) const VERTEX_SIZE: usize = 0x30;
pub(super) const EXHAUST_MATERIAL: &str = "echappement_origine";
const EXHAUST: usize = usize::MAX;

#[derive(Debug)]
pub(super) struct Export {
    pub obj: Vec<u8>,
    pub textures: BTreeSet<String>,
    pub exhaust_texture: Option<&'static str>,
    pub parts: usize,
    pub vertices: usize,
    pub triangles: usize,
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
    let cross_sections = [
        (-1.930, 0.270),
        (-1.820, 0.650),
        (-1.720, 0.878),
        (-1.660, 0.875),
        (-1.630, 0.605), // Rear wheel recess.
        (rear_axle.position[0], 0.605),
        (-0.930, 0.605),
        (-0.890, 0.821),
        (-0.720, 0.815),
        (-0.530, 0.790),
        (-0.200, 0.782),
        (0.220, 0.775),
        (0.480, 0.780),
        (0.620, 0.801),
        (0.715, 0.825),
        (0.785, 0.540), // Front wheel and steering clearance.
        (front_axle.position[0], 0.550),
        (1.535, 0.550),
        (1.610, 0.860),
        (1.690, 0.874),
        (1.830, 0.720),
        (1.980, 0.310),
    ];
    let side_uv = [vertices[193].uv[1], rear_axle.uv[1]];
    faces.truncate(142);
    vertices.truncate(192);
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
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
        let sill_lift = if (-0.94..0.76).contains(&x) {
            0.012
        } else {
            0.0
        };
        let z = start.position[2] + slope * (x - start.position[0]) + sill_lift;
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
                .all(|byte| byte.is_ascii_alphanumeric() || byte == b'_')
        {
            return Err("Nom de texture C3D invalide".into());
        }
        names.push(stem.to_ascii_lowercase());
        material_offset += 16 + layers * 8;
    }
    Ok(names)
}

pub(super) fn export_206(data: &[u8], mtl_name: &str) -> Result<Export> {
    export_model(data, mtl_name, [1, 2, 3, 4], &[13], true, Some("206a1"))
}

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
    let exhaust_tip: Option<(_, _, &[[usize; 3]])> = match exhaust_model {
        Some("206a1") => Some(("ap2dbodf", 72, &[[110, 109, 108], [108, 111, 110]])),
        Some("mina1") => Some(("amcdbodf", 176, &[[208, 207, 206]])),
        Some("stra1") => Some(("alsdbodf", 145, &[[186, 185, 184], [189, 188, 187]])),
        _ => None,
    };

    let mut export = Export {
        obj: Vec::new(),
        textures: BTreeSet::new(),
        exhaust_texture: None,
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

    for (index, node) in nodes.iter().enumerate() {
        let Some(mesh_index) = node.mesh else {
            continue;
        };
        let mesh = records(all_meshes, mesh_index * MESH_SIZE, 1, MESH_SIZE)?;
        if mesh[0x113] != 1 {
            return Err("Nombre de niveaux de détail C3D non pris en charge".into());
        }
        let vertex_count = u32_at(mesh, 0x10)? as usize;
        let triangle_count = u32_at(mesh, 0x28)? as usize;
        let vertices = records(
            all_vertices,
            u32_at(mesh, 0x0c)? as usize,
            vertex_count,
            VERTEX_SIZE,
        )?;
        let triangles = records(
            all_triangles,
            u32_at(mesh, 0x24)? as usize,
            triangle_count,
            TRIANGLE_SIZE,
        )?;

        let mut transforms = Vec::new();
        let mut next = Some(index);
        for _ in 0..node_count {
            let Some(current) = next else {
                break;
            };
            let node = &nodes[current];
            if !node.inherit_parent {
                transforms.push(node);
            }
            next = node.parent;
        }
        if next.is_some() {
            return Err("Cycle dans la hiérarchie C3D".into());
        }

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
        if road && index == 7 {
            recess_left_window_liner(&mut mesh_vertices, &faces)?;
        }
        if road && index == 8 {
            let floor_material = *materials.get(142).ok_or("Fond plat C3D absent")?;
            if materials[142..].iter().any(|&id| id != floor_material) {
                return Err("Matériaux du fond plat C3D incohérents".into());
            }
            trim_undertray(&mut mesh_vertices, &mut faces)?;
            materials.resize(faces.len(), floor_material);
        }
        if road && index == 10 {
            recess_rear_bumper_liner(&mut mesh_vertices, &faces)?;
        }
        if road && index == 5 {
            adjust_headlamp_uvs(&mut mesh_vertices, &faces)?;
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
                    .any(|&id| textures.get(id).map(String::as_str) != Some(texture))
            {
                return Err("Embout d’échappement C3D différent du modèle attendu".into());
            }
            materials[range].fill(EXHAUST);
            export.textures.insert(texture.to_owned());
            export.exhaust_texture = Some(texture);
        }
        writeln!(export.obj, "o {name}")?;
        for vertex in &mesh_vertices {
            let [x, y, z] = vertex.position;
            let [nx, ny, nz] = vertex.normal;
            let [u, v] = vertex.uv;
            writeln!(export.obj, "v {x} {} {z}", -y)?;
            writeln!(export.obj, "vt {u} {v}")?;
            writeln!(export.obj, "vn {nx} {} {nz}", -ny)?;
        }
        export.triangles += faces.len();
        let mut active_material = None;
        for (indices, material) in faces.into_iter().zip(materials) {
            if active_material != Some(material) {
                let name = match material {
                    EXHAUST => EXHAUST_MATERIAL,
                    index => {
                        let texture = textures
                            .get(index)
                            .ok_or("Indice de matériau C3D hors limites")?;
                        export.textures.insert(texture.clone());
                        texture
                    }
                };
                writeln!(export.obj, "usemtl {name}")?;
                active_material = Some(material);
            }
            let [a, b, c] = indices.map(|index| index + export.vertices + 1);
            writeln!(export.obj, "f {a}/{a}/{a} {c}/{c}/{c} {b}/{b}/{b}")?;
        }
        export.parts += 1;
        export.vertices += mesh_vertices.len();
    }
    Ok(export)
}
