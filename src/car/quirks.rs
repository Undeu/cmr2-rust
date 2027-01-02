use crate::Result;

use super::{IMPREZA_ENGINE_BAY, Vertex};

pub(super) fn exhaust_tip_for_model(
    exhaust_model: Option<&str>,
) -> Option<(&'static str, usize, &'static [[usize; 3]])> {
    match exhaust_model {
        Some("205a1") => Some(("ap5dbodf", 98, &[[131, 130, 129]])),
        Some("206a1") => Some(("ap2dbodf", 72, &[[110, 109, 108], [108, 111, 110]])),
        Some("6r4a1") => Some(("a6rdbodf", 114, &[[164, 163, 162], [167, 166, 165]])),
        Some("esca1") => Some(("aesdbodf", 157, &[[151, 150, 149]])),
        Some("f99a1" | "foca1") => Some(("affdbodf", 73, &[[101, 100, 99]])),
        Some("mina1") => Some(("amcdbodf", 176, &[[208, 207, 206]])),
        Some("mita1") => Some(("amldbodf", 61, &[[99, 98, 97]])),
        Some("puma1") => Some(("afpdbodf", 44, &[[52, 51, 50]])),
        Some("siea1") => Some(("afsdbodf", 72, &[[100, 99, 98]])),
        Some("stra1") => Some(("alsdbodf", 145, &[[186, 185, 184], [189, 188, 187]])),
        Some("suba1") => Some(("asidbodf", 81, &[[111, 110, 109]])),
        _ => None,
    }
}

pub(super) fn apply_node_quirks(
    exhaust_model: Option<&str>,
    road: bool,
    index: usize,
    textures: &[String],
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let is_205a1 = exhaust_model == Some("205a1");
    let is_road_206 = road && exhaust_model == Some("206a1");
    let is_6r4a1 = exhaust_model == Some("6r4a1");
    let is_esca1 = exhaust_model == Some("esca1");
    let is_foca1 = matches!(exhaust_model, Some("foca1" | "f99a1"));
    let is_mita1 = exhaust_model == Some("mita1");
    let is_puma1 = exhaust_model == Some("puma1");
    let is_siea1 = exhaust_model == Some("siea1");
    let is_suba1 = exhaust_model == Some("suba1");

    if is_205a1 && index == 8 {
        trim_205_undertray(vertices, faces, materials)?;
    }
    if is_road_206 && index == 7 {
        recess_left_window_liner(vertices, faces)?;
        remove_pillar_liners(vertices, faces, materials, textures)?;
    }
    if is_road_206 && index == 8 {
        let floor_material = *materials.get(142).ok_or("Fond plat C3D absent")?;
        if materials[142..].iter().any(|&id| id != floor_material) {
            return Err("Matériaux du fond plat C3D incohérents".into());
        }
        trim_undertray(vertices, faces)?;
        materials.resize(faces.len(), floor_material);
    }
    if is_road_206 && index == 10 {
        recess_rear_bumper_liner(vertices, faces)?;
    }
    if is_road_206 && index == 5 {
        adjust_headlamp_uvs(vertices, faces)?;
    }
    if is_6r4a1 && index == 8 {
        trim_metro_undertray(vertices, faces, materials)?;
    }
    if is_esca1 && index == 8 {
        trim_escort_undertray(vertices, faces, materials)?;
    }
    if is_foca1 && index == 8 {
        trim_focus_undertray(vertices, faces, materials)?;
    }
    if is_mita1 && index == 8 {
        trim_lancer_undertray(vertices, faces, materials)?;
    }
    if is_puma1 && index == 8 {
        trim_puma_undertray(vertices, faces, materials)?;
    }
    if is_siea1 && index == 8 {
        trim_sierra_undertray(vertices, faces, materials)?;
    }
    if is_suba1 && index == 7 {
        remove_impreza_rear_inner_glass(vertices, faces, materials, textures)?;
    }
    if is_suba1 && index == 8 {
        trim_impreza_undertray(vertices, faces, materials)?;
    }
    if is_suba1 && index == 14 {
        remap_impreza_engine_bay(vertices, faces, materials)?;
    }
    Ok(())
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

fn trim_205_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [239, 238, 237],
        [242, 241, 240],
        [241, 243, 240],
        [240, 243, 244],
        [242, 237, 241],
        [242, 239, 237],
        [246, 244, 245],
        [244, 243, 245],
    ];
    if vertices.len() != 247 || faces.len() != 206 || faces.get(192..200) != Some(&floor) {
        return Err("Fond plat de la 205 différent du modèle attendu".into());
    }
    let floor_material = materials[192];
    if materials[192..200].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat 205 incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 5] = [
        (-1.8611, -0.3443),
        (-1.6786, -0.3528),
        (-0.9535, -0.5019),
        (0.8366, -0.5019),
        (1.8093, -0.5138),
    ];
    let cross_sections: [(f64, f64); 14] = [
        (-1.8611, 0.72),
        (-1.6786, 0.80),
        (-1.64, 0.54), // Rear wheel recess.
        (-1.30, 0.54),
        (-0.96, 0.54),
        (-0.9535, 0.784), // Welded to node 8 sill.
        (-0.4666, 0.679),
        (0.1850, 0.676),
        (0.8366, 0.673),
        (0.85, 0.53), // Front wheel and steering clearance.
        (1.24, 0.53),
        (1.62, 0.53),
        (1.68, 0.80),
        (1.8093, 0.76),
    ];

    faces.drain(192..200);
    materials.drain(192..200);

    // Map strictly into the opaque dark underbody band of ap5glodf
    // (u in [0.43, 0.57], raw_v in [0.30, 0.70]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.43;
    let u_max = 0.57;
    let raw_v_rear = 0.68;
    let raw_v_front = 0.32;
    let x_min = anchors[0].0;
    let x_max = anchors[4].0;
    let max_half_width = 0.80;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[3..5]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let raw_v = raw_v_rear + (raw_v_front - raw_v_rear) * t_x;
        let uv_y = 1.0 - raw_v;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let u = u_min + (u_max - u_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, uv_y],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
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

fn trim_metro_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [35, 34, 33],
        [38, 37, 36],
        [33, 34, 36],
        [33, 36, 37],
        [34, 35, 39],
        [40, 39, 35],
    ];
    if vertices.len() != 265 || faces.len() != 183 || faces.get(170..176) != Some(&floor) {
        return Err("Fond plat de la Metro 6R4 différent du modèle attendu".into());
    }
    let floor_material = materials[170];
    if materials[170..176].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Metro 6R4 incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 4] = [
        (-1.8065, -0.3735),
        (-0.9669, -0.5764),
        (0.7252, -0.6040),
        (1.8104, -0.6373),
    ];
    let cross_sections: [(f64, f64); 14] = [
        (-1.8065, 0.72),
        (-1.69, 0.80),
        (-1.67, 0.56), // Rear wheel recess (inner tire edge ~0.624 m).
        (-1.35, 0.56),
        (-1.00, 0.56),
        (-0.9669, 0.916), // Welded to node 8 sill.
        (-0.6071, 0.940),
        (-0.0863, 0.919),
        (0.7252, 0.887),
        (0.76, 0.48), // Front wheel and steering clearance (inner tire edge ~0.544 m).
        (1.113, 0.48),
        (1.45, 0.48),
        (1.62, 0.86),
        (1.8104, 0.82),
    ];

    faces.drain(170..176);
    materials.drain(170..176);

    // Map strictly into the 100%-opaque dark underbody band of a6rglodf.dds
    // (u in [0.55, 0.66], raw_v in [0.66, 0.72]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.55;
    let u_max = 0.66;
    let raw_v_min = 0.66;
    let raw_v_max = 0.72;
    let x_min = anchors[0].0;
    let x_max = anchors[3].0;
    let max_half_width = 0.940;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[2..4]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let u = u_min + (u_max - u_min) * t_x;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let raw_v = raw_v_min + (raw_v_max - raw_v_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, 1.0 - raw_v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
    }
    Ok(())
}

fn trim_escort_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [119, 118, 117],
        [122, 121, 120],
        [121, 123, 120],
        [122, 117, 121],
        [124, 120, 123],
        [122, 119, 117],
    ];
    if vertices.len() != 148 || faces.len() != 168 || faces.get(136..142) != Some(&floor) {
        return Err("Fond plat de l'Escort différent du modèle attendu".into());
    }
    let floor_material = materials[136];
    if materials[136..142].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Escort incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 4] = [
        (-1.9172, -0.3462),
        (-0.7140, -0.4624),
        (1.0231, -0.4760),
        (1.8613, -0.4278),
    ];
    let cross_sections: [(f64, f64); 14] = [
        (-1.9172, 0.66),
        (-1.50, 0.72),
        (-1.44, 0.50), // Rear wheel recess (inner tire edge ~0.587 m).
        (-1.09, 0.50),
        (-0.74, 0.50),
        (-0.7140, 0.7447), // Welded to node 8 sill.
        (-0.3205, 0.7389),
        (0.8150, 0.7378),
        (1.0231, 0.7378),
        (1.04, 0.48), // Front wheel and steering clearance.
        (1.39, 0.48),
        (1.72, 0.48),
        (1.77, 0.70),
        (1.8613, 0.64),
    ];

    faces.drain(136..142);
    materials.drain(136..142);

    // Map strictly into the 100%-opaque dark underbody band of aesdbodf.dds
    // (u in [0.01, 0.09], raw_v in [0.59, 0.70]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.01;
    let u_max = 0.09;
    let raw_v_min = 0.59;
    let raw_v_max = 0.70;
    let x_min = anchors[0].0;
    let x_max = anchors[3].0;
    let max_half_width = 0.7447;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[2..4]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let raw_v = raw_v_min + (raw_v_max - raw_v_min) * t_x;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let u = u_min + (u_max - u_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, 1.0 - raw_v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
    }
    Ok(())
}

fn trim_focus_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [169, 168, 167],
        [170, 169, 167],
        [172, 171, 169],
        [170, 172, 169],
        [168, 174, 173],
        [167, 168, 173],
    ];
    if vertices.len() != 191 || faces.len() != 151 || faces.get(128..134) != Some(&floor) {
        return Err("Fond plat de la Focus différent du modèle attendu".into());
    }
    let floor_material = materials[128];
    if materials[128..134].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Focus incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 4] = [
        (-1.9980, -0.3441),
        (-1.0361, -0.5813),
        (0.8829, -0.5812),
        (2.0638, -0.5735),
    ];
    let cross_sections: [(f64, f64); 17] = [
        (-1.9980, 0.58),
        (-1.90, 0.68),
        (-1.80, 0.77),
        (-1.78, 0.54),     // Rear wheel recess (inner tire edge ~0.639 m).
        (-1.424, 0.54),
        (-1.06, 0.54),
        (-1.0361, 0.8267), // Welded to node 8 sill (v20/v69).
        (-0.6698, 0.7813), // v46/v90
        (0.5140, 0.7908),  // v16/v65
        (0.8829, 0.7908),  // v169/v170
        (0.90, 0.50),      // Front wheel and steering clearance.
        (1.239, 0.50),
        (1.58, 0.50),
        (1.62, 0.79),
        (1.90, 0.71),
        (2.00, 0.52),
        (2.04, 0.24),
    ];

    faces.drain(128..134);
    materials.drain(128..134);

    // Map strictly into the 100%-opaque dark underbody band of affdbodf.dds
    // (u in [0.02, 0.39], raw_v in [0.625, 0.715]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.02;
    let u_max = 0.39;
    let raw_v_min = 0.625;
    let raw_v_max = 0.715;
    let x_min = anchors[0].0;
    let x_max = anchors[3].0;
    let max_half_width = 0.8267;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[2..4]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let u = u_min + (u_max - u_min) * t_x;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let raw_v = raw_v_min + (raw_v_max - raw_v_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, 1.0 - raw_v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
    }
    Ok(())
}

fn trim_lancer_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [140, 139, 138],
        [143, 142, 141],
        [142, 144, 141],
        [143, 138, 145],
        [138, 139, 145],
        [143, 145, 142],
    ];
    if vertices.len() != 146 || faces.len() != 116 || faces.get(110..116) != Some(&floor) {
        return Err("Fond plat de la Lancer différent du modèle attendu".into());
    }
    let floor_material = materials[110];
    if materials[110..116].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Lancer incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 4] = [
        (-2.0489, -0.3243),
        (-0.8079, -0.5492),
        (0.9797, -0.5411),
        (2.1384, -0.5453),
    ];
    let cross_sections: [(f64, f64); 14] = [
        (-2.0489, 0.72),
        (-1.60, 0.82),
        (-1.54, 0.54), // Rear wheel recess (inner tire edge ~0.614 m).
        (-1.172, 0.54),
        (-0.82, 0.54),
        (-0.8079, 0.907), // Welded to node 8 sill.
        (-0.2323, 0.907),
        (0.9797, 0.907),
        (0.99, 0.50), // Front wheel and steering clearance.
        (1.338, 0.50),
        (1.68, 0.50),
        (1.75, 0.82),
        (2.00, 0.78),
        (2.1384, 0.64),
    ];

    faces.drain(110..116);
    materials.drain(110..116);

    // Map strictly into the 100%-opaque dark underbody band of amldbodf.dds
    // (u in [0.51, 0.59], raw_v in [0.42, 0.80]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.51;
    let u_max = 0.59;
    let raw_v_rear = 0.80;
    let raw_v_front = 0.42;
    let x_min = anchors[0].0;
    let x_max = anchors[3].0;
    let max_half_width = 0.907;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[2..4]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let raw_v = raw_v_rear + (raw_v_front - raw_v_rear) * t_x;
        let uv_y = 1.0 - raw_v;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let u = u_min + (u_max - u_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, uv_y],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
    }
    Ok(())
}

fn trim_puma_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [166, 165, 164],
        [169, 168, 167],
        [169, 165, 166],
        [168, 169, 166],
        [170, 164, 165],
        [164, 170, 171],
    ];
    if vertices.len() != 172 || faces.len() != 157 || faces.get(151..157) != Some(&floor) {
        return Err("Fond plat de la Puma différent du modèle attendu".into());
    }
    let floor_material = materials[151];
    if materials[151..157].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Puma incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 4] = [
        (-1.7846, -0.4486),
        (-0.8586, -0.5290),
        (0.7879, -0.5338),
        (1.9762, -0.5901),
    ];
    let cross_sections: [(f64, f64); 15] = [
        (-1.7846, 0.56),
        (-1.60, 0.72),
        (-1.58, 0.51),     // Rear wheel recess (inner tire edge ~0.588 m).
        (-1.24, 0.51),
        (-0.89, 0.51),
        (-0.8586, 0.7625), // Welded to node 8 sill (v87).
        (-0.3971, 0.6940), // v78
        (0.6834, 0.6940),  // v77
        (0.7879, 0.7590),  // v79
        (0.82, 0.48),      // Front wheel and steering clearance (inner tire edge ~0.610 m).
        (1.207, 0.48),
        (1.56, 0.48),
        (1.62, 0.76),
        (1.78, 0.60),      // Follow curved Puma front bumper inward (v128 |y|=0.756).
        (1.94, 0.25),      // Taper inside rounded nose (v126/v148 |y|=0.293).
    ];

    faces.drain(151..157);
    materials.drain(151..157);

    // Map strictly into the 100%-opaque dark underbody band of afpdbodf.dds
    // (u in [0.05, 0.45], raw_v in [0.315, 0.405]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.05;
    let u_max = 0.45;
    let raw_v_min = 0.315;
    let raw_v_max = 0.405;
    let x_min = anchors[0].0;
    let x_max = anchors[3].0;
    let max_half_width = 0.7625;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[2..4]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let u = u_min + (u_max - u_min) * t_x;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let raw_v = raw_v_min + (raw_v_max - raw_v_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, 1.0 - raw_v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
        }
    }
    Ok(())
}

fn trim_sierra_undertray(
    vertices: &mut Vec<Vertex>,
    faces: &mut Vec<[usize; 3]>,
    materials: &mut Vec<usize>,
) -> Result<()> {
    let floor = [
        [142, 141, 140],
        [145, 144, 143],
        [143, 144, 140],
        [140, 141, 143],
        [142, 146, 141],
        [147, 146, 142],
    ];
    if vertices.len() != 180 || faces.len() != 138 || faces.get(114..120) != Some(&floor) {
        return Err("Fond plat de la Sierra différent du modèle attendu".into());
    }
    let floor_material = materials[114];
    if materials[114..120].iter().any(|&id| id != floor_material) {
        return Err("Matériaux du fond plat Sierra incohérents".into());
    }

    // Longitudinal anchors in C3D Z-up space: (x_fwd, z_up).
    let anchors: [(f64, f64); 4] = [
        (-2.1100, -0.3080),
        (-0.9172, -0.5310),
        (1.0147, -0.5311),
        (2.1937, -0.5494),
    ];
    let cross_sections: [(f64, f64); 14] = [
        (-2.1100, 0.72),
        (-1.68, 0.80),
        (-1.62, 0.53), // Rear wheel recess (inner tire edge ~0.609 m).
        (-1.26, 0.53),
        (-0.92, 0.53),
        (-0.9172, 0.8895), // Welded to node 8 sill.
        (-0.7901, 0.822),
        (0.6960, 0.818),
        (1.0147, 0.888),
        (1.02, 0.50), // Front wheel and steering clearance.
        (1.36, 0.50),
        (1.72, 0.50),
        (1.78, 0.82),
        (2.1937, 0.66),
    ];

    faces.drain(114..120);
    materials.drain(114..120);

    // Map strictly into the 100%-opaque dark underbody band of afsdbodf.dds
    // (u in [0.78, 0.90], raw_v in [0.68, 0.75]; C3D uv.y = 1.0 - raw_v).
    let u_min = 0.78;
    let u_max = 0.90;
    let raw_v_min = 0.68;
    let raw_v_max = 0.75;
    let x_min = anchors[0].0;
    let x_max = anchors[3].0;
    let max_half_width = 0.8895;
    for (section, (x, half_width)) in cross_sections.into_iter().enumerate() {
        let seg = anchors
            .windows(2)
            .find(|w| x <= w[1].0)
            .unwrap_or(&anchors[2..4]);
        let (a, b) = (seg[0], seg[1]);
        let run = b.0 - a.0;
        let slope = (b.1 - a.1) / run;
        let z = a.1 + slope * (x - a.0);
        let t_x = (x - x_min) / (x_max - x_min);
        let u = u_min + (u_max - u_min) * t_x;
        let length = slope.hypot(1.0);
        let index = vertices.len();
        for y in [-half_width, half_width] {
            let raw_v = raw_v_min + (raw_v_max - raw_v_min) * ((y / max_half_width + 1.0) * 0.5);
            vertices.push(Vertex {
                position: [x, y, z],
                normal: [slope / length, 0.0, -1.0 / length],
                uv: [u, 1.0 - raw_v],
            });
        }
        if section > 0 {
            faces.extend([[index - 2, index - 1, index], [index - 1, index + 1, index]]);
            materials.extend([floor_material, floor_material]);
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
