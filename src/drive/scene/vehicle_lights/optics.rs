use crate::drive::damage::ShellLayer;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use super::super::car_mesh::{Alpha, Part};
use super::{LightEmitter, LightKind};
use crate::gfx::*;

pub(in crate::drive::scene) fn generate_lens_corona_texture() -> Texture2D {
    let size = 64u16;
    let mut bytes = vec![0u8; usize::from(size) * usize::from(size) * 4];
    let half = (f32::from(size) - 1.0) * 0.5;
    for y in 0..size {
        for x in 0..size {
            let u = (f32::from(x) - half) / half;
            let v = (f32::from(y) - half) / half;
            let r = (u * u + v * v).sqrt();
            let core = (-r * r * 14.0).exp();
            let ring = (-(r - 0.30) * (r - 0.30) * 42.0).exp() * 0.22;
            let halo = (-r * r * 3.8).exp() * 0.48;
            let edge_fade = (1.0 - (r - 0.72) / 0.28).clamp(0.0, 1.0);
            let intensity = ((core + ring + halo) * edge_fade).clamp(0.0, 1.0);
            let idx = (usize::from(y) * usize::from(size) + usize::from(x)) * 4;
            let c = (intensity * 255.0).round() as u8;
            bytes[idx] = c;
            bytes[idx + 1] = c;
            bytes[idx + 2] = c;
            bytes[idx + 3] = c;
        }
    }
    Texture2D::from_rgba8(size, size, &bytes)
}

pub(in crate::drive::scene) struct HeadlightOpticMesh {
    pub(super) emitter_index: usize,
    pub(super) local_positions: Vec<Vec3>,
    pub(super) local_normals: Vec<Vec3>,
    pub(super) shell_nodes: Vec<usize>,
    pub(super) mesh: Mesh,
}

pub(super) fn closest_point_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> (Vec3, Vec3) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, vec3(1.0, 0.0, 0.0));
    }

    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, vec3(0.0, 1.0, 0.0));
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, vec3(1.0 - v, v, 0.0));
    }

    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, vec3(0.0, 0.0, 1.0));
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, vec3(1.0 - w, 0.0, w));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, vec3(0.0, 1.0 - w, w));
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let u = 1.0 - v - w;
    (a + ab * v + ac * w, vec3(u, v, w))
}

#[inline]
fn rgb_luma(rgb: [f32; 3]) -> f32 {
    0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]
}

#[inline]
fn rgb_saturation(rgb: [f32; 3]) -> f32 {
    let hi = rgb[0].max(rgb[1]).max(rgb[2]);
    let lo = rgb[0].min(rgb[1]).min(rgb[2]);
    if hi <= 1e-4 {
        0.0
    } else {
        (hi - lo) / hi
    }
}

#[inline]
fn color_dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    let dr = a[0] - b[0];
    let dg = a[1] - b[1];
    let db = a[2] - b[2];
    (dr * dr + dg * dg + db * db).sqrt()
}

#[inline]
fn pure_redness(rgb: [f32; 3]) -> f32 {
    (rgb[0] - rgb[1] * 1.15 - rgb[2] * 0.35).max(0.0)
}

#[inline]
pub(super) fn smoothstep_f32(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[inline]
fn image_pixel_rgb(img: &Image, x: usize, y: usize) -> [f32; 3] {
    let idx = (y * usize::from(img.width) + x) * 4;
    [
        f32::from(img.bytes[idx]) / 255.0,
        f32::from(img.bytes[idx + 1]) / 255.0,
        f32::from(img.bytes[idx + 2]) / 255.0,
    ]
}

pub(super) struct OpticField {
    pub(super) intensity: Vec<f32>,
}

pub(super) fn compute_optic_field(
    img: &Image,
    seed_uv: Vec2,
    px_per_m: f32,
    emitter_size: f32,
    kind: LightKind,
    siblings: &[(f32, f32)],
) -> Option<OpticField> {
    let w = usize::from(img.width);
    let h = usize::from(img.height);
    if w == 0 || h == 0 || img.bytes.len() < w * h * 4 {
        return None;
    }

    let u = seed_uv.x.rem_euclid(1.0);
    let v = seed_uv.y.rem_euclid(1.0);
    let sx = ((u * w as f32).floor() as i32).clamp(0, w as i32 - 1);
    let sy = ((v * h as f32).floor() as i32).clamp(0, h as i32 - 1);

    let is_red_lamp = matches!(
        kind,
        LightKind::Taillight | LightKind::CenterBrake | LightKind::RearFog
    );
    let r_seed = (0.045 * px_per_m).clamp(2.0, 10.0) as i32;
    let mut best_x = sx;
    let mut best_y = sy;
    let mut best_score = f32::NEG_INFINITY;
    let mut best_neutral_luma = 0.0_f32;
    for dy in -r_seed..=r_seed {
        let ny = sy + dy;
        if ny < 0 || ny >= h as i32 {
            continue;
        }
        for dx in -r_seed..=r_seed {
            let nx = sx + dx;
            if nx < 0 || nx >= w as i32 {
                continue;
            }
            let dist_px = ((dx * dx + dy * dy) as f32).sqrt();
            if dist_px > r_seed as f32 {
                continue;
            }
            let rgb = image_pixel_rgb(img, nx as usize, ny as usize);
            let luma = rgb_luma(rgb);
            let score = if is_red_lamp {
                let red = pure_redness(rgb);
                rgb[0] * (0.40 + 0.60 * smoothstep_f32(0.04, 0.25, red))
                    - 0.12 * (dist_px / r_seed.max(1) as f32)
            } else {
                let sat = rgb_saturation(rgb);
                if luma > best_neutral_luma && sat < 0.35 {
                    best_neutral_luma = luma;
                }
                luma * (1.0 - 0.55 * sat) - 0.15 * (dist_px / r_seed.max(1) as f32)
            };
            if score > best_score {
                best_score = score;
                best_x = nx;
                best_y = ny;
            }
        }
    }

    // For red-tinted reverse lenses (e.g. Peugeot 206 Phase 1), allow red seed fallback
    // when no clear/white pixel exists near the emitter.
    if kind == LightKind::Reverse && best_neutral_luma < 0.18 {
        let mut best_red_score = f32::NEG_INFINITY;
        for dy in -r_seed..=r_seed {
            let ny = sy + dy;
            if ny < 0 || ny >= h as i32 {
                continue;
            }
            for dx in -r_seed..=r_seed {
                let nx = sx + dx;
                if nx < 0 || nx >= w as i32 {
                    continue;
                }
                let dist_px = ((dx * dx + dy * dy) as f32).sqrt();
                if dist_px > r_seed as f32 {
                    continue;
                }
                let rgb = image_pixel_rgb(img, nx as usize, ny as usize);
                let luma = rgb_luma(rgb);
                let score = rgb[0].max(luma) - 0.12 * (dist_px / r_seed.max(1) as f32);
                if score > best_red_score {
                    best_red_score = score;
                    best_x = nx;
                    best_y = ny;
                }
            }
        }
    }

    let seed_rgb = image_pixel_rgb(img, best_x as usize, best_y as usize);
    let seed_luma = rgb_luma(seed_rgb);
    let seed_redness = pure_redness(seed_rgb);
    let red_tinted_reverse = kind == LightKind::Reverse && seed_redness > 0.08;
    let seed_bright = if is_red_lamp || red_tinted_reverse {
        seed_rgb[0].max(seed_luma)
    } else {
        seed_luma
    };
    if seed_bright < 0.12 {
        return None;
    }

    let (rx_m, ry_m) = match kind {
        LightKind::Headlight => (
            (emitter_size * 1.15).clamp(0.12, 0.21),
            (emitter_size * 0.78).clamp(0.08, 0.15),
        ),
        LightKind::RallyPod => {
            let r = (emitter_size * 0.90).clamp(0.08, 0.14);
            (r, r)
        }
        LightKind::Taillight => (
            (emitter_size * 1.15).clamp(0.11, 0.20),
            (emitter_size * 0.52).clamp(0.05, 0.095),
        ),
        LightKind::CenterBrake => (
            (emitter_size * 1.15).clamp(0.12, 0.22),
            (emitter_size * 0.22).clamp(0.025, 0.045),
        ),
        LightKind::RearFog => (
            (emitter_size * 0.75).clamp(0.055, 0.095),
            (emitter_size * 0.45).clamp(0.032, 0.055),
        ),
        LightKind::Reverse => (
            (emitter_size * 0.62).clamp(0.05, 0.09),
            (emitter_size * 0.52).clamp(0.04, 0.075),
        ),
        LightKind::TurnSignal => return None,
    };
    let max_px = (w.max(h) as f32) * 0.28;
    let lim_x = (rx_m * px_per_m).clamp(6.0, max_px);
    let lim_y = (ry_m * px_per_m).clamp(6.0, max_px);

    let pad_x = (lim_x * 1.15).ceil() as i32;
    let pad_y = (lim_y * 1.15).ceil() as i32;
    let bx0 = (best_x - pad_x).clamp(0, w as i32 - 1) as usize;
    let bx1 = (best_x + pad_x).clamp(0, w as i32 - 1) as usize;
    let by0 = (best_y - pad_y).clamp(0, h as i32 - 1) as usize;
    let by1 = (best_y + pad_y).clamp(0, h as i32 - 1) as usize;
    let lw = bx1 - bx0 + 1;
    let lh = by1 - by0 + 1;

    // Continuous geodesic light-reach propagation (Dijkstra) inside local bounding box.
    const INF_COST: f32 = 1e9;
    const MAX_COST: f32 = 3.5;
    let mut dist = vec![INF_COST; lw * lh];
    let mut heap: BinaryHeap<Reverse<(u32, usize, usize)>> = BinaryHeap::new();
    let sx_l = (best_x as usize) - bx0;
    let sy_l = (best_y as usize) - by0;
    dist[sy_l * lw + sx_l] = 0.0;
    heap.push(Reverse((0.0_f32.to_bits(), sx_l, sy_l)));

    let base_step = 0.22 / lim_x.max(lim_y).max(4.0);
    while let Some(Reverse((cost_bits, cx, cy))) = heap.pop() {
        let cur_cost = f32::from_bits(cost_bits);
        let cidx = cy * lw + cx;
        if cur_cost > dist[cidx] || cur_cost > MAX_COST {
            continue;
        }
        let cur_rgb = image_pixel_rgb(img, bx0 + cx, by0 + cy);
        for (ox, oy) in [(-1i32, 0i32), (1, 0), (0, -1), (0, 1)] {
            let nx_i = cx as i32 + ox;
            let ny_i = cy as i32 + oy;
            if nx_i < 0 || nx_i >= lw as i32 || ny_i < 0 || ny_i >= lh as i32 {
                continue;
            }
            let nx = nx_i as usize;
            let ny = ny_i as usize;
            let nxt_rgb = image_pixel_rgb(img, bx0 + nx, by0 + ny);
            let nxt_luma = rgb_luma(nxt_rgb);
            let nxt_sat = rgb_saturation(nxt_rgb);
            let cur_red = pure_redness(cur_rgb);
            let nxt_red = pure_redness(nxt_rgb);
            let nxt_bright = if is_red_lamp || red_tinted_reverse {
                nxt_rgb[0].max(nxt_luma)
            } else {
                nxt_luma
            };
            let dark_barrier = if is_red_lamp || red_tinted_reverse {
                // Dark red horizontal ribs inside taillights stay permeable while black bezels/paint block light.
                (1.0 - smoothstep_f32(0.06, 0.24, nxt_bright))
                    * (1.0 - smoothstep_f32(0.05, 0.16, nxt_red))
                    * 0.55
            } else if kind == LightKind::Reverse {
                (1.0 - smoothstep_f32(0.08, 0.30, nxt_bright)) * 0.55
            } else {
                (1.0 - smoothstep_f32(0.04, 0.20, nxt_bright)) * 0.26
            };
            let edge_barrier = if (is_red_lamp || red_tinted_reverse) && cur_red > 0.06 && nxt_red > 0.06 {
                0.0
            } else if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                smoothstep_f32(0.22, 0.60, color_dist(cur_rgb, nxt_rgb)) * 0.24
            } else {
                smoothstep_f32(0.10, 0.42, color_dist(cur_rgb, nxt_rgb)) * 0.48
            };
            let compartment_pen = if is_red_lamp && seed_redness > 0.08 {
                (1.0 - smoothstep_f32(0.04, 0.20, nxt_red)) * 0.55
            } else if !red_tinted_reverse
                && matches!(kind, LightKind::Headlight | LightKind::RallyPod | LightKind::Reverse)
            {
                smoothstep_f32(0.22, 0.54, nxt_sat)
                    * (1.0 - smoothstep_f32(0.68, 0.92, nxt_luma))
                    * 0.38
            } else {
                0.0
            };
            let next_cost = cur_cost + base_step + dark_barrier + edge_barrier + compartment_pen;
            if next_cost <= MAX_COST {
                let nidx = ny * lw + nx;
                if next_cost < dist[nidx] {
                    dist[nidx] = next_cost;
                    heap.push(Reverse((next_cost.to_bits(), nx, ny)));
                }
            }
        }
    }

    let mut reach: Vec<f32> = dist
        .into_iter()
        .map(|c| if c >= INF_COST * 0.5 { 0.0 } else { (-c * 1.15).exp() })
        .collect();
    let mut tmp = vec![0.0_f32; lw * lh];

    // 2-pass separable [0.25, 0.5, 0.25] blur for silky progressive falloff.
    for _ in 0..2 {
        for y in 0..lh {
            let row = y * lw;
            for x in 0..lw {
                let xl = x.saturating_sub(1);
                let xr = (x + 1).min(lw - 1);
                tmp[row + x] = 0.25 * reach[row + xl] + 0.5 * reach[row + x] + 0.25 * reach[row + xr];
            }
        }
        for y in 0..lh {
            let yu = y.saturating_sub(1);
            let yd = (y + 1).min(lh - 1);
            for x in 0..lw {
                reach[y * lw + x] = 0.25 * tmp[yu * lw + x] + 0.5 * tmp[y * lw + x] + 0.25 * tmp[yd * lw + x];
            }
        }
    }

    let mut intensity = vec![0.0_f32; w * h];
    let best_x_f = best_x as f32;
    let best_y_f = best_y as f32;
    for ly in 0..lh {
        let gy = by0 + ly;
        let dy = (gy as f32 - best_y_f) / lim_y;
        for lx in 0..lw {
            let gx = bx0 + lx;
            let dx = (gx as f32 - best_x_f) / lim_x;
            let r_env = (dx * dx + dy * dy).sqrt();
            let spatial = 1.0 - smoothstep_f32(0.30, 1.05, r_env);
            let light_reach = reach[ly * lw + lx];
            if light_reach <= 0.001 && spatial <= 0.001 {
                continue;
            }
            let rgb = image_pixel_rgb(img, gx, gy);
            let luma = rgb_luma(rgb);
            let sat = rgb_saturation(rgb);
            let (tex_w, detail_bright) = if is_red_lamp || red_tinted_reverse {
                // Normalize by seed brightness so darker red taillights (e.g. 206 right) glow evenly.
                let rel_r = (rgb[0] / seed_bright.max(0.28)).clamp(0.0, 1.2);
                let luma_w = smoothstep_f32(0.10, 0.65, rel_r);
                let sim_w = 1.0 - smoothstep_f32(0.18, 0.58, color_dist(rgb, seed_rgb));
                let red_factor = if is_red_lamp && seed_redness > 0.08 {
                    0.20 + 0.80 * smoothstep_f32(0.04, 0.24, pure_redness(rgb))
                } else {
                    1.0
                };
                (
                    luma_w * (0.35 + 0.65 * sim_w) * red_factor,
                    rel_r.clamp(0.0, 1.0),
                )
            } else if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                let luma_w = smoothstep_f32(0.05, 0.38, luma);
                let neutral_w = 1.0
                    - smoothstep_f32(0.22, 0.58, sat) * (1.0 - smoothstep_f32(0.70, 0.92, luma));
                let sim_w = 1.0 - smoothstep_f32(0.18, 0.58, color_dist(rgb, seed_rgb));
                (luma_w * neutral_w * (0.55 + 0.45 * sim_w), luma)
            } else {
                let luma_w = smoothstep_f32(0.06, 0.55, luma);
                let neutral_w = 1.0
                    - smoothstep_f32(0.22, 0.58, sat) * (1.0 - smoothstep_f32(0.70, 0.92, luma));
                let sim_w = 1.0 - smoothstep_f32(0.18, 0.58, color_dist(rgb, seed_rgb));
                (luma_w * neutral_w * (0.35 + 0.65 * sim_w), luma)
            };
            let mut part_mask = 1.0_f32;
            if kind == LightKind::Taillight {
                if let Some(upper_y) = siblings
                    .iter()
                    .filter(|&&(sx, sy)| (sx - best_x_f).abs() < lim_x * 1.15 && sy < best_y_f - 3.0)
                    .map(|&(_, sy)| sy)
                    .reduce(f32::max)
                {
                    let y_split = 0.5 * (best_y_f + upper_y);
                    part_mask = smoothstep_f32(y_split - 4.0, y_split + 4.0, gy as f32);
                }
            } else if kind == LightKind::Reverse {
                for &(sib_x, sib_y) in siblings {
                    let vx = sib_x - best_x_f;
                    let vy = sib_y - best_y_f;
                    let len_sq = vx * vx + vy * vy;
                    if len_sq > 1.0 {
                        let t = ((gx as f32 - best_x_f) * vx + (gy as f32 - best_y_f) * vy) / len_sq;
                        part_mask *= 1.0 - smoothstep_f32(0.35, 0.65, t);
                    }
                }
            }
            let reflector_floor = if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                0.64 + 0.36 * tex_w
            } else {
                0.28 + 0.72 * tex_w
            };
            let reflector = light_reach * spatial * reflector_floor * part_mask;
            let bulb_core = 0.60 * (-r_env * r_env * 3.6).exp() * light_reach * part_mask;
            let reflector_weight = if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                0.82
            } else {
                0.75
            };
            let detail_mod = if matches!(kind, LightKind::Headlight | LightKind::RallyPod) {
                0.72 + 0.28 * detail_bright
            } else {
                0.45 + 0.55 * detail_bright
            };
            let val = ((reflector * reflector_weight + bulb_core) * detail_mod).clamp(0.0, 1.0);
            intensity[gy * w + gx] = val;
        }
    }

    Some(OpticField { intensity })
}

struct SelectedTri {
    part_idx: usize,
    indices: [usize; 3],
    bary: Vec3,
    dist: f32,
    face_normal: Vec3,
}

fn collect_emitter_tris(
    emitter: &LightEmitter,
    parts: &[Part],
    alpha_filter: Alpha,
) -> Vec<SelectedTri> {
    let max_d = (emitter.size * 1.9).clamp(0.24, 0.42);
    let mut selected = Vec::new();
    for (part_idx, part) in parts.iter().enumerate() {
        if part.mount.wheel.is_some()
            || part.layer != ShellLayer::Exterior
            || part.texture_name.is_empty()
            || part.alpha != alpha_filter
        {
            continue;
        }
        for tri in part.mesh.indices.chunks_exact(3) {
            let i0 = usize::from(tri[0]);
            let i1 = usize::from(tri[1]);
            let i2 = usize::from(tri[2]);
            let p0 = part.rest_positions[i0];
            let p1 = part.rest_positions[i1];
            let p2 = part.rest_positions[i2];
            let fn_dir = (p1 - p0).cross(p2 - p0).normalize_or_zero();
            if fn_dir.dot(emitter.local_dir) <= 0.20 {
                continue;
            }
            let (closest, bary) = closest_point_on_triangle(emitter.local_pos, p0, p1, p2);
            let delta = closest - emitter.local_pos;
            if delta.dot(emitter.local_dir).abs() >= 0.24 {
                continue;
            }
            let dist = delta.length();
            if dist < max_d {
                selected.push(SelectedTri {
                    part_idx,
                    indices: [i0, i1, i2],
                    bary,
                    dist,
                    face_normal: fn_dir,
                });
            }
        }
    }
    selected
}

pub(in crate::drive::scene) fn build_headlight_optics(
    emitters: &[LightEmitter],
    parts: &[Part],
    texture_images: &HashMap<String, Image>,
) -> (Vec<HeadlightOpticMesh>, Vec<bool>) {
    struct EmitterSeed {
        tris: Vec<SelectedTri>,
        tex_name: String,
        seed_uv: Vec2,
        px_per_m: f32,
        w: usize,
        h: usize,
    }

    let mut seeds: Vec<Option<EmitterSeed>> = Vec::with_capacity(emitters.len());
    for emitter in emitters {
        let mut tris = collect_emitter_tris(emitter, parts, Alpha::Opaque);
        if tris.is_empty() {
            tris = collect_emitter_tris(emitter, parts, Alpha::Glass);
        }
        if tris.is_empty() {
            seeds.push(None);
            continue;
        }
        let seed_tri = tris
            .iter()
            .min_by(|a, b| a.dist.total_cmp(&b.dist))
            .unwrap();
        let seed_part = &parts[seed_tri.part_idx];
        let tex_name = seed_part.texture_name.clone();
        let Some(img) = texture_images.get(&tex_name) else {
            seeds.push(None);
            continue;
        };
        let w = usize::from(img.width);
        let h = usize::from(img.height);
        if w == 0 || h == 0 {
            seeds.push(None);
            continue;
        }
        let [s0, s1, s2] = seed_tri.indices;
        let uv0 = seed_part.local[s0].uv;
        let uv1 = seed_part.local[s1].uv;
        let uv2 = seed_part.local[s2].uv;
        let seed_uv = uv0 * seed_tri.bary.x + uv1 * seed_tri.bary.y + uv2 * seed_tri.bary.z;

        let p0 = seed_part.rest_positions[s0];
        let p1 = seed_part.rest_positions[s1];
        let p2 = seed_part.rest_positions[s2];
        let mut scale_sum = 0.0_f32;
        let mut scale_n = 0.0_f32;
        for (pa, pb, ua, ub) in [(p0, p1, uv0, uv1), (p1, p2, uv1, uv2), (p2, p0, uv2, uv0)] {
            let world_len = (pb - pa).length();
            let px_len = (((ub.x - ua.x) * w as f32).powi(2) + ((ub.y - ua.y) * h as f32).powi(2)).sqrt();
            if world_len > 1e-4 && px_len > 0.5 {
                scale_sum += px_len / world_len;
                scale_n += 1.0;
            }
        }
        let px_per_m = if scale_n > 0.0 {
            (scale_sum / scale_n).clamp(32.0, 2048.0)
        } else {
            160.0
        };
        seeds.push(Some(EmitterSeed {
            tris,
            tex_name,
            seed_uv,
            px_per_m,
            w,
            h,
        }));
    }

    let mut optics = Vec::new();
    let mut has_optic = vec![false; emitters.len()];

    for (emitter_index, emitter) in emitters.iter().enumerate() {
        if emitter.kind == LightKind::TurnSignal {
            continue;
        }
        let Some(seed) = seeds[emitter_index].as_ref() else {
            continue;
        };
        let seed_tex_name = seed.tex_name.clone();
        let seed_uv = seed.seed_uv;
        let px_per_m = seed.px_per_m;
        let w = seed.w;
        let h = seed.h;
        let Some(img) = texture_images.get(&seed_tex_name) else {
            continue;
        };

        let mut siblings = Vec::new();
        if matches!(emitter.kind, LightKind::Taillight | LightKind::Reverse) {
            for (other_idx, other) in emitters.iter().enumerate() {
                if other_idx == emitter_index
                    || other.kind == emitter.kind
                    || !matches!(
                        other.kind,
                        LightKind::Taillight | LightKind::Reverse | LightKind::TurnSignal
                    )
                {
                    continue;
                }
                if let Some(other_seed) = seeds[other_idx].as_ref()
                    && other_seed.tex_name == seed_tex_name
                    && (other_seed.seed_uv.x - seed_uv.x).abs() <= 0.14
                    && (other_seed.seed_uv.y - seed_uv.y).abs() <= 0.14
                {
                    let u = other_seed.seed_uv.x.rem_euclid(1.0);
                    let v = other_seed.seed_uv.y.rem_euclid(1.0);
                    siblings.push((u * w as f32, v * h as f32));
                }
            }
        }

        let Some(optic_field) =
            compute_optic_field(img, seed_uv, px_per_m, emitter.size, emitter.kind, &siblings)
        else {
            continue;
        };

        let tris: Vec<&SelectedTri> = seed
            .tris
            .iter()
            .filter(|t| {
                let part = &parts[t.part_idx];
                if part.texture_name != seed_tex_name {
                    return false;
                }
                let near_seed = t.indices.iter().any(|&vi| {
                    let uv = part.local[vi].uv;
                    (uv.x - seed_uv.x).abs() <= 0.24 && (uv.y - seed_uv.y).abs() <= 0.24
                });
                if near_seed {
                    return true;
                }
                let u0 = t.indices.iter().map(|&vi| part.local[vi].uv.x).fold(f32::INFINITY, f32::min);
                let u1 = t.indices.iter().map(|&vi| part.local[vi].uv.x).fold(f32::NEG_INFINITY, f32::max);
                let v0 = t.indices.iter().map(|&vi| part.local[vi].uv.y).fold(f32::INFINITY, f32::min);
                let v1 = t.indices.iter().map(|&vi| part.local[vi].uv.y).fold(f32::NEG_INFINITY, f32::max);
                let tx0 = ((u0 * w as f32).floor() as i32).clamp(0, w as i32 - 1) as usize;
                let tx1 = ((u1 * w as f32).ceil() as i32).clamp(0, w as i32 - 1) as usize;
                let ty0 = ((v0 * h as f32).floor() as i32).clamp(0, h as i32 - 1) as usize;
                let ty1 = ((v1 * h as f32).ceil() as i32).clamp(0, h as i32 - 1) as usize;
                (ty0..=ty1).any(|y| (tx0..=tx1).any(|x| optic_field.intensity[y * w + x] > 0.01))
            })
            .collect();
        if tris.is_empty() {
            continue;
        }

        let mut u_min = f32::INFINITY;
        let mut u_max = f32::NEG_INFINITY;
        let mut v_min = f32::INFINITY;
        let mut v_max = f32::NEG_INFINITY;
        for t in &tris {
            let part = &parts[t.part_idx];
            for &vi in &t.indices {
                let uv = part.local[vi].uv;
                u_min = u_min.min(uv.x);
                u_max = u_max.max(uv.x);
                v_min = v_min.min(uv.y);
                v_max = v_max.max(uv.y);
            }
        }

        let use_crop = u_min >= 0.0 && u_max <= 1.0 && v_min >= 0.0 && v_max <= 1.0;
        let (x0, x1, y0, y1) = if use_crop {
            let mut x0 = ((u_min * w as f32).floor() as i32 - 1).clamp(0, w as i32 - 1) as usize;
            let mut x1 = ((u_max * w as f32).ceil() as i32 + 1).clamp(0, w as i32 - 1) as usize;
            let mut y0 = ((v_min * h as f32).floor() as i32 - 1).clamp(0, h as i32 - 1) as usize;
            let mut y1 = ((v_max * h as f32).ceil() as i32 + 1).clamp(0, h as i32 - 1) as usize;
            if x1 + 1 < x0 + 4 {
                x1 = (x0 + 3).min(w - 1);
                if x1 + 1 < x0 + 4 {
                    x0 = x1.saturating_sub(3);
                }
            }
            if y1 + 1 < y0 + 4 {
                y1 = (y0 + 3).min(h - 1);
                if y1 + 1 < y0 + 4 {
                    y0 = y1.saturating_sub(3);
                }
            }
            (x0, x1, y0, y1)
        } else {
            (0, w - 1, 0, h - 1)
        };

        let crop_w = x1 - x0 + 1;
        let crop_h = y1 - y0 + 1;
        let mut bytes = vec![0u8; crop_w * crop_h * 4];
        for cy in 0..crop_h {
            let sy = y0 + cy;
            for cx in 0..crop_w {
                let sx = x0 + cx;
                let intensity = optic_field.intensity[sy * w + sx];
                if intensity <= 0.001 {
                    continue;
                }
                let s = intensity.clamp(0.0, 1.0).sqrt();
                let c = (s * 255.0).round() as u8;
                let out_idx = (cy * crop_w + cx) * 4;
                bytes[out_idx] = c;
                bytes[out_idx + 1] = c;
                bytes[out_idx + 2] = c;
                bytes[out_idx + 3] = c;
            }
        }

        let texture = Texture2D::from_rgba8(crop_w as u16, crop_h as u16, &bytes);
        texture.set_filter(FilterMode::Linear);

        let mut local_positions = Vec::with_capacity(tris.len() * 3);
        let mut local_normals = Vec::with_capacity(tris.len() * 3);
        let mut shell_nodes = Vec::with_capacity(tris.len() * 3);
        let mut vertices = Vec::with_capacity(tris.len() * 3);
        let mut indices = Vec::with_capacity(tris.len() * 3);

        let crop_w_f = crop_w as f32;
        let crop_h_f = crop_h as f32;
        let x0_f = x0 as f32;
        let y0_f = y0 as f32;
        let w_f = w as f32;
        let h_f = h as f32;

        for t in &tris {
            let part = &parts[t.part_idx];
            for &vi in &t.indices {
                let pos = part.rest_positions[vi];
                let norm = part
                    .rest_normals
                    .get(vi)
                    .copied()
                    .filter(|n| n.length_squared() > 1e-4)
                    .unwrap_or(t.face_normal)
                    .normalize_or_zero();
                let node = part.shell_nodes.get(vi).copied().unwrap_or(0);
                let raw_uv = part.local[vi].uv;
                let uv = if use_crop {
                    vec2(
                        (raw_uv.x * w_f - x0_f) / crop_w_f,
                        (raw_uv.y * h_f - y0_f) / crop_h_f,
                    )
                } else {
                    raw_uv
                };
                let out_i = vertices.len() as u16;
                local_positions.push(pos);
                local_normals.push(norm);
                shell_nodes.push(node);
                vertices.push(Vertex::new2(pos, uv, WHITE));
                indices.push(out_i);
            }
        }

        has_optic[emitter_index] = true;
        optics.push(HeadlightOpticMesh {
            emitter_index,
            local_positions,
            local_normals,
            shell_nodes,
            mesh: Mesh {
                vertices,
                indices,
                texture: Some(texture),
            },
        });
    }

    (optics, has_optic)
}

