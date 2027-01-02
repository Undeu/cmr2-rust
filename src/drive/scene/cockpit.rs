use std::collections::HashMap;
use std::path::Path;

use crate::color_u8;
use crate::drive::damage::ShellLayer;
use crate::drive::panels::PanelId;
use crate::drive::physics::Car;
use crate::drive::suspension::STEERING_LOCK;
use crate::gfx::{
    AlphaMode as Alpha, FilterMode, Image, Quat, StaticMesh, Texture2D, Vec2, Vec3, Vertex, WHITE,
    vec2, vec3,
};
use crate::{Result, decode};

use super::car_mesh::{Part, car_image};
use super::compute_gopro_mounts_from_triangles;
pub(super) struct CockpitPart {
    pub(super) mesh: StaticMesh,
    pub(super) alpha: Alpha,
    pub(super) rotates_with_wheel: bool,
}

pub(super) struct CockpitScene {
    pub(super) parts: Vec<CockpitPart>,
    pub(super) windshield: Option<CockpitPart>,
    pub(super) side_windows: Option<CockpitPart>,
    pub(super) wheel_pivot: Vec3,
    pub(super) wheel_axis: Vec3,
    pub(super) eye_local: Vec3,
    pub(super) steering_wheel_lock_rad: f32,
}

pub(super) fn load_installed_cockpit(
    game: &Path,
    stem: &str,
    body_y_offset: f32,
    filter_override: Option<&crate::drive::vehicle::CockpitFilterSpec>,
    steering_wheel_max_deg: Option<f32>,
) -> Result<Option<CockpitScene>> {
    let filter = filter_override
        .cloned()
        .unwrap_or_else(|| crate::drive::vehicle::CockpitFilterSpec::default_for_stem(stem));
    let model_path = game.join("Game/Cars").join(format!("{stem}.c3d"));
    let tex_path = game.join("Game/Cars").join(format!("{stem}.bfl"));
    if !model_path.is_file() || !tex_path.is_file() {
        return Ok(None);
    }
    let model_bytes = decode(&model_path)?;
    let cockpit = crate::car::parse_cockpit(&model_bytes)?;
    let tex_archive_bytes = decode(&tex_path)?;
    let entries = crate::archive(&tex_archive_bytes)?;

    let mut textures = HashMap::new();
    for name in &cockpit.textures {
        let filename = format!("{name}.dds");
        if let Some((_, bytes)) = entries
            .iter()
            .find(|(entry_name, _)| entry_name.eq_ignore_ascii_case(&filename))
        {
            let img = car_image(bytes)?;
            let tex = Texture2D::from_image_3d(&img, false);
            textures.insert(name.clone(), tex);
        }
    }

    let wheel_node = cockpit.steering_wheel_node;
    let wheel_pivot = wheel_node
        .and_then(|idx| cockpit.nodes.get(idx))
        .map(|node| {
            vec3(
                node.origin[0],
                node.origin[1] + body_y_offset,
                node.origin[2],
            )
        })
        .unwrap_or(vec3(0.35, 0.12 + body_y_offset, 0.28));

    let mut parts = Vec::new();
    let mut min_bounds = Vec3::splat(f32::INFINITY);
    let mut max_bounds = Vec3::splat(f32::NEG_INFINITY);
    let mut wheel_positions = Vec::new();
    let mut wheel_rim_source: Option<(Vec<Vec3>, Vec<Vec3>, Vec<Vec2>, Vec<u16>, Texture2D)> = None;

    for node in &cockpit.nodes {
        // Remove the two driver hand nodes (children of the steering wheel node).
        if wheel_node.is_some_and(|w| node.parent == Some(w)) {
            continue;
        }
        if filter.skip_nodes.contains(&node.index) {
            continue;
        }
        let rotates_with_wheel = wheel_node == Some(node.index);
        for sub in &node.submeshes {
            if filter.skip_textures.iter().any(|t| t == &sub.texture) {
                continue;
            }
            let Some(texture) = textures.get(&sub.texture).cloned() else {
                continue;
            };
            let alpha = Alpha::Mask;
            let mut local = Vec::with_capacity(sub.positions.len());
            let mut sub_normals = Vec::with_capacity(sub.positions.len());
            let mut sub_uvs = Vec::with_capacity(sub.positions.len());
            let mut vertices = Vec::with_capacity(sub.positions.len());
            for ((&p, &n), &uv) in sub
                .positions
                .iter()
                .zip(&sub.normals)
                .zip(&sub.uvs)
            {
                let pos = vec3(p[0], p[1] + body_y_offset, p[2]);
                let norm = Vec3::from_array(n).normalize_or_zero();
                let uv2 = vec2(uv[0], uv[1]);
                min_bounds = min_bounds.min(pos);
                max_bounds = max_bounds.max(pos);
                if rotates_with_wheel {
                    wheel_positions.push(pos);
                }
                local.push(pos);
                sub_normals.push(norm);
                sub_uvs.push(uv2);
                vertices.push(Vertex::lit(pos, uv2, WHITE, norm));
            }
            let mut indices = Vec::with_capacity(sub.indices.len());
            for tri in sub.indices.chunks_exact(3) {
                let clipped = filter.node_clip_rules.iter().any(|rule| {
                    if rule.node != node.index {
                        return false;
                    }
                    tri.iter().any(|&idx| {
                        let p = sub.positions[usize::from(idx)];
                        rule.max_z.is_some_and(|mz| p[2] > mz)
                            || rule
                                .abs_x_and_max_y
                                .is_some_and(|[ax, my]| p[0].abs() > ax && p[1] < my)
                            || rule.min_y.is_some_and(|my| p[1] > my)
                    })
                });
                if clipped {
                    continue;
                }
                indices.extend_from_slice(tri);
            }
            if indices.is_empty() {
                continue;
            }
            if let Some(mirror_rule) = filter
                .mirror_left_rules
                .iter()
                .find(|r| r.node == node.index && r.texture == sub.texture)
            {
                let mut m_local = Vec::new();
                let mut m_verts = Vec::new();
                let mut m_indices = Vec::new();
                for tri in indices.chunks_exact(3) {
                    let ps = [
                        local[usize::from(tri[0])],
                        local[usize::from(tri[1])],
                        local[usize::from(tri[2])],
                    ];
                    let ok_min_x = mirror_rule
                        .min_x
                        .is_none_or(|mx| ps.iter().all(|p| p.x >= mx));
                    let ok_max_y = mirror_rule
                        .max_y_offset
                        .is_none_or(|my| ps.iter().all(|p| p.y <= my + body_y_offset));
                    let ok_min_y = mirror_rule
                        .min_y_offset
                        .is_none_or(|my| ps.iter().all(|p| p.y >= my + body_y_offset));
                    let ok_pos_x = !mirror_rule.any_positive_x || ps.iter().any(|p| p.x > 0.0);
                    let include = ok_min_x && ok_max_y && ok_min_y && ok_pos_x;
                    if !include {
                        continue;
                    }
                    let Ok(base) = u16::try_from(m_local.len()) else {
                        break;
                    };
                    for &vi in tri {
                        let i = usize::from(vi);
                        let p = local[i];
                        let mp = vec3(-p.x, p.y, p.z);
                        let n = sub_normals[i];
                        let mn = vec3(-n.x, n.y, n.z).normalize_or_zero();
                        m_local.push(mp);
                        m_verts.push(Vertex::lit(mp, sub_uvs[i], WHITE, mn));
                    }
                    // Flip triangle winding when mirroring across X so normals face inward.
                    m_indices.extend_from_slice(&[base, base + 2, base + 1]);
                }
                if !m_indices.is_empty() {
                    let indices_u32: Vec<u32> = m_indices.into_iter().map(u32::from).collect();
                    parts.push(CockpitPart {
                        mesh: StaticMesh::new(&m_verts, &indices_u32, Some(texture.clone())),
                        alpha,
                        rotates_with_wheel: false,
                    });
                }
            }
            if rotates_with_wheel
                && wheel_rim_source
                    .as_ref()
                    .is_none_or(|(_, _, _, prev_idx, _)| indices.len() > prev_idx.len())
            {
                wheel_rim_source = Some((
                    local.clone(),
                    sub_normals,
                    sub_uvs,
                    indices.clone(),
                    texture.clone(),
                ));
            }
            let indices_u32: Vec<u32> = indices.into_iter().map(u32::from).collect();
            parts.push(CockpitPart {
                mesh: StaticMesh::new(&vertices, &indices_u32, Some(texture)),
                alpha,
                rotates_with_wheel,
            });
        }
    }

    // PC cockpit steering wheels lie in a vertical XY plane (tilt < 1°); compute the true
    // rim center from the wheel bounding box so the wheel never wobbles or pitches when turning.
    let wheel_axis = Vec3::Z;
    let wheel_pivot = if !wheel_positions.is_empty() {
        let mut wmin = Vec3::splat(f32::INFINITY);
        let mut wmax = Vec3::splat(f32::NEG_INFINITY);
        for &p in &wheel_positions {
            wmin = wmin.min(p);
            wmax = wmax.max(p);
        }
        vec3(
            (wmin.x + wmax.x) * 0.5,
            (wmin.y + wmax.y) * 0.5,
            (wmin.z + wmax.z) * 0.5,
        )
    } else {
        wheel_pivot
    };

    if let Some((ref rim_pos, ref rim_norm, ref rim_uv, ref rim_idx, ref rim_tex)) =
        wheel_rim_source
        && let Some(patch) = fill_steering_wheel_gaps(
            wheel_pivot,
            wheel_axis,
            rim_pos,
            rim_norm,
            rim_uv,
            rim_idx,
            rim_tex.clone(),
        )
    {
        parts.push(patch);
    }

    // Seal the passenger-side gap between the 4:3 dashboard/Tripmaster (X=-0.35..-0.65) and the
    // mirrored right door card (X=-0.73) on 206a5 ultrawide screens using the real flocked/alcantara
    // dashboard texture (`ap2int02`, U[0.14..0.36] V[0.77..0.97]) and matching shaded normals.
    if stem == "206a5" {
        let dash_tex = textures.get("ap2int02").cloned();
        let y_bot = -0.54 + body_y_offset;
        let y_top = 0.158 + body_y_offset;
        let y_mid = 0.100 + body_y_offset;
        let cap_local = vec![
            // Upper dash side shelf tucked smoothly into the passenger dash slope out to the door
            vec3(-0.48, y_top, 0.74),
            vec3(-0.79, y_top, 0.74),
            vec3(-0.79, y_mid, 0.56),
            vec3(-0.48, y_mid, 0.56),
            // Lower dash bulkhead down to the passenger footwell (behind the Tripmaster pod)
            vec3(-0.32, y_mid, 0.565),
            vec3(-0.79, y_mid, 0.565),
            vec3(-0.79, y_bot, 0.565),
            vec3(-0.32, y_bot, 0.565),
            // Right inner footwell / lower door backing closing between Z=0.565 and Z=-0.06
            vec3(-0.76, y_mid, 0.565),
            vec3(-0.76, y_mid, -0.06),
            vec3(-0.76, y_bot, -0.06),
            vec3(-0.76, y_bot, 0.565),
        ];
        let u0 = 0.14_f32;
        let u1 = 0.36_f32;
        let v0 = 0.77_f32;
        let v1 = 0.97_f32;
        let top_norm = vec3(0.0, 0.85, -0.52).normalize();
        let front_norm = vec3(0.0, -0.15, -0.98).normalize();
        let side_norm = Vec3::X;
        let top_col = WHITE;
        let front_col = color_u8!(175, 175, 175, 255);
        let side_col = color_u8!(150, 150, 150, 255);
        let cap_uvs = [
            vec2(u0, v0), vec2(u1, v0), vec2(u1, v1), vec2(u0, v1),
            vec2(u0, v0), vec2(u1, v0), vec2(u1, v1), vec2(u0, v1),
            vec2(u0, v0), vec2(u1, v0), vec2(u1, v1), vec2(u0, v1),
        ];
        let cap_cols = [
            top_col, top_col, top_col, top_col,
            front_col, front_col, front_col, front_col,
            side_col, side_col, side_col, side_col,
        ];
        let cap_norms = [
            top_norm, top_norm, top_norm, top_norm,
            front_norm, front_norm, front_norm, front_norm,
            side_norm, side_norm, side_norm, side_norm,
        ];
        let cap_verts: Vec<Vertex> = cap_local
            .iter()
            .zip(cap_uvs)
            .zip(cap_cols)
            .zip(cap_norms)
            .map(|(((&p, uv), col), norm)| Vertex::lit(p, uv, col, norm))
            .collect();
        let cap_indices: Vec<u32> = vec![
            0, 1, 2, 0, 2, 3, 0, 2, 1, 0, 3, 2,
            4, 5, 6, 4, 6, 7, 4, 6, 5, 4, 7, 6,
            8, 9, 10, 8, 10, 11, 8, 10, 9, 8, 11, 10,
        ];
        parts.push(CockpitPart {
            mesh: StaticMesh::new(&cap_verts, &cap_indices, dash_tex),
            alpha: Alpha::Opaque,
            rotates_with_wheel: false,
        });
    }

    if parts.is_empty() {
        return Ok(None);
    }

    let eye_y = (wheel_pivot.y + 0.24).min(max_bounds.y - 0.10);
    let eye_local = vec3(wheel_pivot.x, eye_y, wheel_pivot.z - 0.42);
    let steering_wheel_lock_rad = steering_wheel_max_deg
        .filter(|deg| deg.is_finite() && *deg > 0.0)
        .map(f32::to_radians)
        .unwrap_or_else(|| match stem {
            "206a5" => 270.0_f32.to_radians(), // 1.5 turns lock-to-lock (WRC quick rack)
            "stra5" => 405.0_f32.to_radians(), // 2.25 turns lock-to-lock
            "mina5" => 420.0_f32.to_radians(), // 2.33 turns lock-to-lock
            _ => 270.0_f32.to_radians(),
        });

    Ok(Some(CockpitScene {
        parts,
        windshield: None,
        side_windows: None,
        wheel_pivot,
        wheel_axis,
        eye_local,
        steering_wheel_lock_rad,
    }))
}

/// Bridges missing angular rim segments left behind when hiding the original driver hands by
/// cloning and revolving real intact rim triangles (exact elliptical profile, normals, UVs,
/// and alcantara texture) from the top of the same steering wheel mesh.
pub(super) fn fill_steering_wheel_gaps(
    wheel_pivot: Vec3,
    axis: Vec3,
    positions: &[Vec3],
    normals: &[Vec3],
    uvs: &[Vec2],
    indices: &[u16],
    texture: Texture2D,
) -> Option<CockpitPart> {
    if positions.len() < 32 || indices.len() < 9 {
        return None;
    }
    let axis = axis.normalize();
    let basis_u = Vec3::X;
    let basis_v = axis.cross(basis_u).normalize();

    let mut max_r = 0.0_f32;
    for &p in positions {
        let rel = p - wheel_pivot;
        max_r = max_r.max(rel.dot(basis_u).hypot(rel.dot(basis_v)));
    }
    if max_r < 0.10 {
        return None;
    }

    let angle_of = |p: Vec3| -> f32 {
        let rel = p - wheel_pivot;
        rel.dot(basis_v)
            .atan2(rel.dot(basis_u))
            .rem_euclid(std::f32::consts::TAU)
    };
    let radius_of = |p: Vec3| -> f32 {
        let rel = p - wheel_pivot;
        rel.dot(basis_u).hypot(rel.dot(basis_v))
    };

    const SECTORS: usize = 72; // 5° per bin
    let step_rad = std::f32::consts::TAU / SECTORS as f32;
    let mut tri_bins = [0usize; SECTORS];
    let mut rim_tris: Vec<([usize; 3], f32)> = Vec::new();

    for tri in indices.chunks_exact(3) {
        let idx = [usize::from(tri[0]), usize::from(tri[1]), usize::from(tri[2])];
        let r0 = radius_of(positions[idx[0]]);
        let r1 = radius_of(positions[idx[1]]);
        let r2 = radius_of(positions[idx[2]]);
        if r0.min(r1).min(r2) > max_r * 0.78 {
            let centroid = (positions[idx[0]] + positions[idx[1]] + positions[idx[2]]) / 3.0;
            let ang = angle_of(centroid);
            let bin = ((ang / std::f32::consts::TAU) * SECTORS as f32).floor() as usize % SECTORS;
            tri_bins[bin] += 1;
            rim_tris.push((idx, ang));
        }
    }
    if rim_tris.len() < 12 {
        return None;
    }

    // Find a clean spoke-free intact donor arc near the top of the wheel (75°..115°).
    let donor_a0 = 75.0_f32.to_radians();
    let donor_a1 = 115.0_f32.to_radians();
    let donor_tris: Vec<([usize; 3], f32)> = rim_tris
        .iter()
        .copied()
        .filter(|&(_, ang)| ang >= donor_a0 && ang <= donor_a1)
        .collect();
    if donor_tris.len() < 6 {
        return None;
    }
    let donor_min = donor_tris
        .iter()
        .map(|&(_, a)| a)
        .fold(f32::INFINITY, f32::min);
    let donor_max = donor_tris
        .iter()
        .map(|&(_, a)| a)
        .fold(f32::NEG_INFINITY, f32::max);
    let donor_span = (donor_max - donor_min).max(10.0_f32.to_radians());

    // Find contiguous genuine hand-cutout gaps (>= 3 consecutive empty 5° sectors = >= 15°).
    let mut visited = [false; SECTORS];
    let mut gaps: Vec<(f32, f32)> = Vec::new();
    for start in 0..SECTORS {
        if tri_bins[start] != 0 || visited[start] {
            continue;
        }
        let mut s = start;
        while tri_bins[(s + SECTORS - 1) % SECTORS] == 0 && !visited[(s + SECTORS - 1) % SECTORS] {
            s = (s + SECTORS - 1) % SECTORS;
            if s == start {
                break;
            }
        }
        let mut len = 0usize;
        let mut cur = s;
        while tri_bins[cur] == 0 && !visited[cur] && len < SECTORS {
            visited[cur] = true;
            cur = (cur + 1) % SECTORS;
            len += 1;
        }
        if len >= 3 && len < SECTORS / 2 {
            let a0 = s as f32 * step_rad;
            let a1 = (s + len) as f32 * step_rad;
            gaps.push((a0, a1));
        }
    }
    if gaps.is_empty() {
        return None;
    }

    let mut local = Vec::new();
    let mut vertices = Vec::new();
    let mut out_indices = Vec::new();
    let pad = 6.5_f32.to_radians();

    for (gap_a0, gap_a1) in gaps {
        let target_a0 = gap_a0 - pad;
        let target_a1 = gap_a1 + pad;
        let total_span = target_a1 - target_a0;
        let tiles = (total_span / (donor_span * 0.80)).ceil().max(1.0) as usize;
        let tile_advance = total_span / tiles as f32;

        for tile in 0..tiles {
            let tile_start = target_a0 + tile as f32 * tile_advance;
            let tile_end = if tile + 1 == tiles {
                target_a1 + 3.0_f32.to_radians()
            } else {
                tile_start + tile_advance + 4.0_f32.to_radians()
            };
            let delta = tile_start - donor_min;
            let rot = Quat::from_axis_angle(axis, delta);

            for &(tri_idx, orig_ang) in &donor_tris {
                let new_ang = orig_ang + delta;
                if new_ang < tile_start - 4.0_f32.to_radians() || new_ang > tile_end {
                    continue;
                }
                let Ok(base) = u16::try_from(local.len()) else {
                    break;
                };
                for vi in tri_idx {
                    let pos = wheel_pivot + rot * (positions[vi] - wheel_pivot);
                    let norm = (rot * normals[vi]).normalize_or_zero();
                    local.push(pos);
                    vertices.push(Vertex::lit(pos, uvs[vi], WHITE, norm));
                }
                out_indices.extend_from_slice(&[base, base + 1, base + 2]);
            }
        }
    }

    if out_indices.is_empty() {
        return None;
    }
    let indices_u32: Vec<u32> = out_indices.into_iter().map(u32::from).collect();
    Some(CockpitPart {
        mesh: StaticMesh::new(&vertices, &indices_u32, Some(texture)),
        alpha: Alpha::Mask,
        rotates_with_wheel: true,
    })
}

#[derive(Clone, Copy)]
pub(super) enum CockpitControlKind {
    SteeringWheel,
    Shifter,
    Handbrake,
    ClutchPedal,
    BrakePedal,
    ThrottlePedal,
}

#[derive(Clone, Copy)]
pub(super) struct CockpitControl {
    pub(super) kind: CockpitControlKind,
    pub(super) pivot: Vec3,
}

impl CockpitControl {
    pub(super) fn from_positions(kind: CockpitControlKind, positions: &[Vec3]) -> Option<Self> {
        if positions.is_empty() {
            return None;
        }
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for &p in positions {
            min = min.min(p);
            max = max.max(p);
        }
        let center = (min + max) * 0.5;
        let pivot = match kind {
            CockpitControlKind::SteeringWheel => center,
            CockpitControlKind::Shifter | CockpitControlKind::Handbrake => {
                vec3(center.x, min.y, center.z)
            }
            CockpitControlKind::ClutchPedal
            | CockpitControlKind::BrakePedal
            | CockpitControlKind::ThrottlePedal => vec3(center.x, max.y, center.z),
        };
        Some(Self { kind, pivot })
    }

    pub(super) fn rotation(self, car: &Car) -> Quat {
        match self.kind {
            CockpitControlKind::SteeringWheel => {
                let axis = vec3(0.0, -0.2474, 0.9689).normalize();
                let angle = -(car.steering / STEERING_LOCK).clamp(-1.0, 1.0)
                    * 270.0_f32.to_radians();
                Quat::from_axis_angle(axis, angle)
            }
            CockpitControlKind::Shifter => {
                Quat::from_axis_angle(Vec3::X, car.cockpit.shifter * 14.0_f32.to_radians())
            }
            CockpitControlKind::Handbrake => {
                Quat::from_axis_angle(Vec3::X, -car.cockpit.handbrake * 24.0_f32.to_radians())
            }
            CockpitControlKind::ClutchPedal => {
                Quat::from_axis_angle(Vec3::X, -car.cockpit.clutch * 20.0_f32.to_radians())
            }
            CockpitControlKind::BrakePedal => {
                Quat::from_axis_angle(Vec3::X, -car.cockpit.brake * 15.0_f32.to_radians())
            }
            CockpitControlKind::ThrottlePedal => {
                Quat::from_axis_angle(Vec3::X, -car.cockpit.throttle * 22.0_f32.to_radians())
            }
        }
    }
}

pub(super) fn build_cockpit_glass_parts(
    parts: &[Part],
    texture_images: &HashMap<String, Image>,
    beltline_y: f32,
) -> (Option<CockpitPart>, Option<CockpitPart>) {
    let mut ws_local = Vec::new();
    let mut ws_verts = Vec::new();
    let mut ws_indices = Vec::new();
    let mut ws_tex_name: Option<String> = None;
    let mut ws_untextured = false;
    let ws_gladf_tint = color_u8!(48, 72, 70, 26);

    let mut sw_local = Vec::new();
    let mut sw_verts = Vec::new();
    let mut sw_indices = Vec::new();
    let side_tint = color_u8!(68, 102, 98, 72);

    for part in parts
        .iter()
        .filter(|p| {
            p.alpha == Alpha::Glass
                && (p.texture_name.contains("glodf") || p.texture_name.contains("gladf"))
        })
    {
        // Collect windshield triangles first so we know their exact V span for non-mirrored sunstrip UVs.
        let mut ws_tris = Vec::new();
        let mut v_min = f32::INFINITY;
        let mut v_max = f32::NEG_INFINITY;
        for tri in part.mesh.indices.chunks_exact(3) {
            let idx = [usize::from(tri[0]), usize::from(tri[1]), usize::from(tri[2])];
            let [a, b, c] = idx.map(|i| part.rest_positions[i]);
            let center = (a + b + c) / 3.0;
            let n = (b - a).cross(c - a).normalize_or_zero();
            if center.y >= beltline_y + 0.10 && n.y > 0.55 && n.z > 0.20 {
                for i in idx {
                    let v = part.local[i].uv.y;
                    v_min = v_min.min(v);
                    v_max = v_max.max(v);
                }
                ws_tris.push(idx);
            } else if center.y >= beltline_y && center.z >= -0.45 && n.x.abs() > 0.60 {
                let Ok(base) = u16::try_from(sw_local.len()) else {
                    continue;
                };
                for i in idx {
                    let mut p = part.rest_positions[i];
                    // Push side windows slightly outward (+0.035m in ±X) so Z-test keeps the
                    // cockpit A-pillars, rollcage tubes, and silver door sills razor-sharp in front,
                    // while stretching front/top/bottom edges so there is zero triangular gap.
                    p.x += p.x.signum() * 0.035;
                    if p.z > 0.25 {
                        p.z += 0.20;
                    }
                    if p.y < beltline_y + 0.25 {
                        p.y -= 0.10;
                    }
                    if p.y > beltline_y + 0.45 {
                        p.y += 0.08;
                    }
                    sw_local.push(p);
                    sw_verts.push(Vertex::new2(p, Vec2::ZERO, side_tint));
                }
                // Flip winding inward toward the cabin.
                sw_indices.extend_from_slice(&[base, base + 2, base + 1]);
            }
        }
        if !ws_tris.is_empty() && v_min.is_finite() && v_max.is_finite() {
            let is_gladf = part.texture_name.contains("gladf");
            if is_gladf {
                ws_untextured = true;
            } else if ws_tex_name.is_none() {
                ws_tex_name = Some(part.texture_name.clone());
            }
            let v_sum = v_min + v_max;
            for idx in ws_tris {
                let Ok(base) = u16::try_from(ws_local.len()) else {
                    break;
                };
                for i in idx {
                    // Push windshield +0.04m forward (+Z) so the PC cockpit A-pillars and rollcage
                    // tubes always sit strictly inside the cabin in front of the glass.
                    let mut p = part.rest_positions[i];
                    p.z += 0.04;
                    if is_gladf {
                        p.z += 0.04;
                        p.x += p.x.signum() * 0.04;
                        if p.y > beltline_y + 0.35 {
                            p.y += 0.06;
                        }
                        ws_local.push(p);
                        ws_verts.push(Vertex::new2(p, Vec2::ZERO, ws_gladf_tint));
                    } else {
                        let uv = part.local[i].uv;
                        // Mirror across the windshield width so the exterior sunstrip reads
                        // left-to-right ("pas miroir") from the driver's seat.
                        let inner_uv = vec2(uv.x, v_sum - uv.y);
                        ws_local.push(p);
                        ws_verts.push(Vertex::new2(p, inner_uv, WHITE));
                    }
                }
                // Flip winding inward toward the driver.
                ws_indices.extend_from_slice(&[base, base + 2, base + 1]);
            }
        }
    }

    let windshield = if !ws_indices.is_empty() {
        if ws_untextured {
            let indices_u32: Vec<u32> = ws_indices.into_iter().map(u32::from).collect();
            Some(CockpitPart {
                mesh: StaticMesh::new(&ws_verts, &indices_u32, None),
                alpha: Alpha::Glass,
                rotates_with_wheel: false,
            })
        } else {
            ws_tex_name
                .as_deref()
                .and_then(|name| texture_images.get(name))
                .map(|src| {
                    // Keep opaque colored sunstrip (e.g. blue/gold GEFCO), black gasket, and wipers
                    // crisp, convert bright neutral exterior roof/A-pillar paint on the atlas border
                    // into dark interior trim so no white exterior paint bleeds inside, and soften
                    // clear-glass alpha so the road stays vivid from inside the cockpit.
                    let mut img = src.clone();
                    for px in img.bytes.chunks_exact_mut(4) {
                        if px[3] < 190 {
                            px[3] = ((px[3] as f32) * 0.58).round() as u8;
                        } else {
                            let mn = px[0].min(px[1]).min(px[2]);
                            let mx = px[0].max(px[1]).max(px[2]);
                            if mn > 120 && mx - mn < 38 {
                                px[0] = 18;
                                px[1] = 19;
                                px[2] = 21;
                            }
                        }
                    }
                    let tex = Texture2D::from_image_srgb(&img);
                    tex.set_filter(FilterMode::Linear);
                    let indices_u32: Vec<u32> = ws_indices.into_iter().map(u32::from).collect();
                    CockpitPart {
                        mesh: StaticMesh::new(&ws_verts, &indices_u32, Some(tex)),
                        alpha: Alpha::Glass,
                        rotates_with_wheel: false,
                    }
                })
        }
    } else {
        None
    };

    let side_windows = if !sw_indices.is_empty() {
        let indices_u32: Vec<u32> = sw_indices.into_iter().map(u32::from).collect();
        Some(CockpitPart {
            mesh: StaticMesh::new(&sw_verts, &indices_u32, None),
            alpha: Alpha::Glass,
            rotates_with_wheel: false,
        })
    } else {
        None
    };

    (windshield, side_windows)
}

#[allow(clippy::too_many_arguments)]
pub(super) fn filter_front_cockpit_indices(
    indices: &[u16],
    rest_positions: &[Vec3],
    panel_id: Option<PanelId>,
    is_strut: bool,
    wheel: Option<usize>,
    is_cockpit_control: bool,
    layer: ShellLayer,
    alpha: Alpha,
    firewall_z: f32,
    _lhd: bool,
) -> Vec<u16> {
    if matches!(
        panel_id,
        Some(PanelId::Hood | PanelId::MirrorL | PanelId::MirrorR)
    ) || is_strut
    {
        return indices.to_vec();
    }
    if is_cockpit_control
        || layer == ShellLayer::Rollcage
        || alpha == Alpha::Glass
        || matches!(
            panel_id,
            Some(PanelId::Tailgate | PanelId::DoorL | PanelId::DoorR)
        )
        || wheel.is_some()
    {
        return Vec::new();
    }
    let mut kept = Vec::new();
    for tri in indices.chunks_exact(3) {
        let all_front = tri
            .iter()
            .all(|&idx| rest_positions[usize::from(idx)].z >= firewall_z);
        if all_front {
            kept.extend_from_slice(tri);
        }
    }
    kept
}

#[cfg(test)]
mod gopro_mount_tests {
    use super::*;

    #[test]
    pub(super) fn front_cockpit_filter_keeps_hood_and_front_body_but_excludes_cabin() {
        let verts = [
            // Front hood/fender triangle (z >= 0.78)
            vec3(-0.5, 0.2, 0.85),
            vec3(0.5, 0.2, 0.85),
            vec3(0.0, 0.1, 1.80),
            // Cabin roof triangle (z < 0.78, center)
            vec3(-0.3, 0.75, -0.2),
            vec3(0.3, 0.75, -0.2),
            vec3(0.0, 0.75, 0.4),
            // Passenger-side A-pillar triangle (LHD: x <= -0.52, z >= -0.35)
            vec3(-0.65, 0.30, 0.55),
            vec3(-0.60, 0.70, 0.25),
            vec3(-0.70, 0.30, 0.25),
        ];
        let indices = [0, 1, 2, 3, 4, 5, 6, 7, 8];

        let hood_kept = filter_front_cockpit_indices(
            &indices,
            &verts,
            Some(PanelId::Hood),
            false,
            None,
            false,
            ShellLayer::Exterior,
            Alpha::Opaque,
            0.78,
            true,
        );
        assert_eq!(hood_kept.len(), 9);

        let pass_door_kept = filter_front_cockpit_indices(
            &indices,
            &verts,
            Some(PanelId::DoorR),
            false,
            None,
            false,
            ShellLayer::Exterior,
            Alpha::Opaque,
            0.78,
            true,
        );
        assert!(pass_door_kept.is_empty());

        let driver_door_kept = filter_front_cockpit_indices(
            &indices,
            &verts,
            Some(PanelId::DoorL),
            false,
            None,
            false,
            ShellLayer::Exterior,
            Alpha::Opaque,
            0.78,
            true,
        );
        assert!(driver_door_kept.is_empty());

        let body_kept = filter_front_cockpit_indices(
            &indices,
            &verts,
            None,
            false,
            None,
            false,
            ShellLayer::Exterior,
            Alpha::Opaque,
            0.78,
            true,
        );
        assert_eq!(body_kept, vec![0, 1, 2]);

        for w in 0..4 {
            let wheel_kept = filter_front_cockpit_indices(
                &indices,
                &verts,
                None,
                false,
                Some(w),
                false,
                ShellLayer::Exterior,
                Alpha::Opaque,
                0.78,
                true,
            );
            assert!(wheel_kept.is_empty(), "wheel {w} must be hidden in cockpit view");
        }
    }

    #[test]
    pub(super) fn gopro_mounts_sit_realistically_on_hood_and_front_bumper() {
        // Synthetic 206-like exterior: roof at y=0.79 (z in -0.5..0.3), hood at y=0.29 (z in 0.7..1.8),
        // front bumper face at z=2.0 (y in -0.30..0.05).
        let tris = [
            // Roof
            [vec3(-0.6, 0.79, -0.5), vec3(0.6, 0.79, -0.5), vec3(0.6, 0.79, 0.3)],
            [vec3(-0.6, 0.79, -0.5), vec3(0.6, 0.79, 0.3), vec3(-0.6, 0.79, 0.3)],
            // Hood
            [vec3(-0.7, 0.29, 0.7), vec3(0.7, 0.29, 0.7), vec3(0.7, 0.29, 1.8)],
            [vec3(-0.7, 0.29, 0.7), vec3(0.7, 0.29, 1.8), vec3(-0.7, 0.29, 1.8)],
            // Front bumper
            [vec3(-0.5, -0.30, 2.0), vec3(0.5, -0.30, 2.0), vec3(0.5, 0.05, 2.0)],
            [vec3(-0.5, -0.30, 2.0), vec3(0.5, 0.05, 2.0), vec3(-0.5, 0.05, 2.0)],
        ];
        let (hood, bumper) = compute_gopro_mounts_from_triangles(&tris);
        assert!((hood.y - (0.29 + 0.14)).abs() < 1e-4, "hood={hood:?}");
        assert!(hood.y < 0.79, "hood camera should sit below the roof");
        assert!((bumper.z - 2.04).abs() < 1e-4, "bumper={bumper:?}");
        assert!(
            bumper.y > -0.30 && bumper.y < 0.05,
            "bumper camera should sit at bumper height, got {bumper:?}"
        );
    }
}

