use std::collections::{BTreeMap, BTreeSet, HashMap};

use glam::*;

use crate::drive::stage_model::StageVertex;

/// Raw extracted vertical banner quad from `temp.sht` (`ban_*`).
#[derive(Clone, Debug)]
pub(crate) struct ClothBannerSpec {
    pub texture: Vec<u8>,
    pub _texture_name: String,
    /// Four corners in world space: `[bottom_left, bottom_right, top_left, top_right]`.
    pub corners: [Vec3; 4],
    /// UVs matching `corners`.
    pub uvs: [Vec2; 4],
    /// Geometric face normal pointing toward the authored front face.
    pub _normal: Vec3,
    pub width: f32,
    pub height: f32,
}

impl ClothBannerSpec {
    pub fn center(&self) -> Vec3 {
        (self.corners[0] + self.corners[1] + self.corners[2] + self.corners[3]) * 0.25
    }
}

/// Deduplicate paired front/back `ban_*` triangles into clean single-sheet quads.
/// Returns the specs created and a set of face indices (into `ban_faces`) consumed as cloth.
pub(in crate::drive) fn extract_banner_specs(
    ban_faces: &[(usize, String, Vec<u8>, [StageVertex; 3])],
) -> (Vec<ClothBannerSpec>, BTreeSet<usize>) {
    // Group triangles by quantized 3D position key pairs? Easier: collect unique 3D vertices
    // per (material_name) connected by shared edges (position-quantized to 1 cm).
    let mut by_name: BTreeMap<&str, Vec<(usize, &[u8], &[StageVertex; 3])>> = BTreeMap::new();
    for (idx, name, tex, tri) in ban_faces {
        by_name
            .entry(name.as_str())
            .or_default()
            .push((*idx, tex.as_slice(), tri));
    }

    let quant = |p: Vec3| -> [i32; 3] {
        [
            (p.x * 100.0).round() as i32,
            (p.y * 100.0).round() as i32,
            (p.z * 100.0).round() as i32,
        ]
    };

    let mut specs = Vec::new();
    let mut consumed = BTreeSet::new();

    for (name, faces) in by_name {
        if faces.is_empty() {
            continue;
        }
        // Pair triangles into coplanar 4-corner quads (handles chained same-texture banners
        // placed end-to-end inside the same temp.sht cell object!) and deduplicate paired
        // front/back sheets by their sorted 4 quantized corner positions.
        let face_normal = |tri: &[StageVertex; 3]| -> Vec3 {
            (tri[1].position - tri[0].position)
                .cross(tri[2].position - tri[0].position)
                .normalize_or_zero()
        };
        let mut used = vec![false; faces.len()];
        let mut quad_groups: BTreeMap<[[i32; 3]; 4], Vec<usize>> = BTreeMap::new();
        for i in 0..faces.len() {
            if used[i] {
                continue;
            }
            let ti = faces[i].2;
            let ni = face_normal(ti);
            let ki: [[i32; 3]; 3] = [quant(ti[0].position), quant(ti[1].position), quant(ti[2].position)];
            for j in (i + 1)..faces.len() {
                if used[j] {
                    continue;
                }
                let tj = faces[j].2;
                let nj = face_normal(tj);
                if ni.dot(nj).abs() < 0.96 {
                    continue;
                }
                let kj: [[i32; 3]; 3] = [quant(tj[0].position), quant(tj[1].position), quant(tj[2].position)];
                let shared = kj.iter().filter(|p| ki.contains(p)).count();
                if shared == 2 {
                    let mut all_keys: Vec<[i32; 3]> = ki.into_iter().collect();
                    for p in kj {
                        if !all_keys.contains(&p) {
                            all_keys.push(p);
                        }
                    }
                    if all_keys.len() == 4 {
                        all_keys.sort();
                        let qkey: [[i32; 3]; 4] = [all_keys[0], all_keys[1], all_keys[2], all_keys[3]];
                        used[i] = true;
                        used[j] = true;
                        quad_groups.entry(qkey).or_default().extend([i, j]);
                        break;
                    }
                }
            }
        }

        for comp_fis in quad_groups.into_values() {
            // Collect unique 3D positions in this quad.
            let mut unique_pos: BTreeMap<[i32; 3], Vec3> = BTreeMap::new();
            for &fi in &comp_fis {
                for v in faces[fi].2 {
                    unique_pos.entry(quant(v.position)).or_insert(v.position);
                }
            }
            if unique_pos.len() != 4 {
                continue;
            }
            let mut pts: Vec<Vec3> = unique_pos.into_values().collect();
            let center = (pts[0] + pts[1] + pts[2] + pts[3]) * 0.25;

            // Find the horizontal span axis (largest XZ separation).
            let mut best_span = Vec2::ZERO;
            let mut best_len_sq = 0.0_f32;
            for i in 0..4 {
                for j in (i + 1)..4 {
                    let d = (pts[j] - pts[i]).xz();
                    let l2 = d.length_squared();
                    if l2 > best_len_sq {
                        best_len_sq = l2;
                        best_span = d;
                    }
                }
            }
            if best_len_sq < 1.5 * 1.5 {
                continue;
            }
            let horiz_dir = best_span / best_len_sq.sqrt();
            // Split into left (negative projection) and right (positive projection).
            pts.sort_by(|a, b| {
                let pa = (*a - center).xz().dot(horiz_dir);
                let pb = (*b - center).xz().dot(horiz_dir);
                pa.total_cmp(&pb)
            });
            let (left_pair, right_pair) = pts.split_at_mut(2);
            left_pair.sort_by(|a, b| a.y.total_cmp(&b.y));
            right_pair.sort_by(|a, b| a.y.total_cmp(&b.y));
            let bl = left_pair[0];
            let tl = left_pair[1];
            let br = right_pair[0];
            let tr = right_pair[1];

            let height_l = (tl - bl).length();
            let height_r = (tr - br).length();
            let height = 0.5 * (height_l + height_r);
            let width = 0.5 * ((br - bl).length() + (tr - tl).length());

            if !(0.6..=4.0).contains(&height) || !(1.5..=25.0).contains(&width) {
                continue;
            }
            // Reject horizontal sheets/arches that aren't vertical banners.
            let up_l = (tl - bl).normalize_or_zero();
            let up_r = (tr - br).normalize_or_zero();
            if up_l.y < 0.7 || up_r.y < 0.7 {
                continue;
            }

            // Collect UVs from a single consistent winding side so text reads cleanly.
            // Prefer the face whose `u` increases left-to-right when viewed from the front.
            let first_face = faces[comp_fis[0]];
            let mut chosen_uvs: Option<[Vec2; 4]> = None;
            let corners = [bl, br, tl, tr];
            for &fi in &comp_fis {
                let tri = faces[fi].2;
                let mut u_map: HashMap<[i32; 3], Vec2> = HashMap::new();
                for &fj in &comp_fis {
                    // Pair triangles sharing the same winding normal direction.
                    let t_j = faces[fj].2;
                    let n_i = (tri[1].position - tri[0].position).cross(tri[2].position - tri[0].position);
                    let n_j = (t_j[1].position - t_j[0].position).cross(t_j[2].position - t_j[0].position);
                    if n_i.dot(n_j) > 0.0 {
                        for v in t_j {
                            u_map.entry(quant(v.position)).or_insert(v.uv);
                        }
                    }
                }
                if u_map.len() == 4 {
                    let cand = [
                        u_map[&quant(bl)],
                        u_map[&quant(br)],
                        u_map[&quant(tl)],
                        u_map[&quant(tr)],
                    ];
                    let tri_n = (tri[1].position - tri[0].position)
                        .cross(tri[2].position - tri[0].position)
                        .normalize_or_zero();
                    // Prefer the side where `u` goes from 0 (left) to 1 (right) facing the banner's +Z/+X road side.
                    if chosen_uvs.is_none() || (cand[1].x > cand[0].x && tri_n.length_squared() > 0.5) {
                        chosen_uvs = Some(cand);
                        if cand[1].x > cand[0].x && tri_n.z >= 0.0 {
                            break;
                        }
                    }
                }
            }
            let uvs = chosen_uvs.unwrap_or([
                vec2(0.0, 1.0),
                vec2(1.0, 1.0),
                vec2(0.0, 0.0),
                vec2(1.0, 0.0),
            ]);
            let normal = (br - bl).cross(tl - bl).normalize_or_zero();

            for &fi in &comp_fis {
                consumed.insert(faces[fi].0);
            }

            specs.push(ClothBannerSpec {
                texture: first_face.1.to_vec(),
                _texture_name: name.to_owned(),
                corners,
                uvs,
                _normal: if normal.length_squared() > 0.5 {
                    normal
                } else {
                    Vec3::Z
                },
                width,
                height,
            });
        }
    }

    (specs, consumed)
}
