use std::sync::OnceLock;

use crate::gfx::{FilterMode, Rect, Texture2D};

pub(super) const ATLAS_SIZE: u16 = 512;
pub(super) const GRID: usize = 4;
pub(super) const TILE_COUNT: usize = GRID * GRID;
const CELL_PX: usize = ATLAS_SIZE as usize / GRID; // 128
const MARGIN_PX: usize = 2;

static ATLAS_BYTES: OnceLock<Vec<u8>> = OnceLock::new();

pub(super) fn atlas_bytes() -> &'static [u8] {
    ATLAS_BYTES.get_or_init(generate_atlas_bytes)
}

pub(super) fn build_texture() -> Texture2D {
    let tex = Texture2D::from_rgba8(ATLAS_SIZE, ATLAS_SIZE, atlas_bytes());
    tex.set_filter(FilterMode::Linear);
    tex
}

pub(super) fn tile_uv(index: usize) -> Rect {
    let idx = index % TILE_COUNT;
    let gx = idx % GRID;
    let gy = idx / GRID;
    let size = f32::from(ATLAS_SIZE);
    let x = (gx * CELL_PX + MARGIN_PX) as f32 / size;
    let y = (gy * CELL_PX + MARGIN_PX) as f32 / size;
    let w = (CELL_PX - 2 * MARGIN_PX) as f32 / size;
    Rect::new(x, y, w, w)
}

#[inline]
fn hash_u32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    x
}

#[inline]
fn hash2(ix: i32, iy: i32, seed: u32) -> f32 {
    let h = hash_u32(
        (ix as u32).wrapping_mul(0x9e37_79b1)
            ^ (iy as u32).wrapping_mul(0x85eb_ca77)
            ^ seed.wrapping_mul(0xc2b2_ae3d),
    );
    (h & 0x00ff_ffff) as f32 / 16_777_215.0
}

#[inline]
fn fade(t: f32) -> f32 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

fn value_noise(x: f32, y: f32, seed: u32) -> f32 {
    let ix = x.floor() as i32;
    let iy = y.floor() as i32;
    let fx = fade(x - ix as f32);
    let fy = fade(y - iy as f32);
    let a = hash2(ix, iy, seed);
    let b = hash2(ix + 1, iy, seed);
    let c = hash2(ix, iy + 1, seed);
    let d = hash2(ix + 1, iy + 1, seed);
    let top = a + (b - a) * fx;
    let bot = c + (d - c) * fx;
    top + (bot - top) * fy
}

fn fbm(x: f32, y: f32, seed: u32, octaves: u32) -> f32 {
    let mut sum = 0.0_f32;
    let mut amp = 0.5_f32;
    let mut freq = 1.0_f32;
    let mut norm = 0.0_f32;
    for oct in 0..octaves {
        sum += amp * value_noise(x * freq, y * freq, seed.wrapping_add(oct * 101));
        norm += amp;
        amp *= 0.5;
        freq *= 2.04;
    }
    sum / norm
}

fn smoothstep(edge0: f32, edge1: f32, x: f32) -> f32 {
    let t = ((x - edge0) / (edge1 - edge0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Evaluates an amorphous, feather-soft FBM smoke veil and erosion field for a single tile in [-1, 1]^2.
/// No circular lobes or Worley cauliflower domes: overlapping sprites fuse into a continuous cloud.
fn eval_puff(u: f32, v: f32, tile_idx: usize) -> (f32, f32) {
    let seed = (tile_idx as u32 + 1).wrapping_mul(0x045d_9f3b);
    let r2 = u * u + v * v;
    let r = r2.sqrt();
    if r >= 0.97 {
        return (0.0, 0.0);
    }

    // Per-tile random rotation and mild anisotropic squash so overlapping tiles never stamp circles.
    let angle = hash2(tile_idx as i32, 7, seed ^ 0x31) * std::f32::consts::TAU;
    let (sa, ca) = angle.sin_cos();
    let aspect = 0.80 + 0.40 * hash2(tile_idx as i32, 13, seed ^ 0x47);
    let ru = (u * ca - v * sa) * aspect;
    let rv = (u * sa + v * ca) / aspect;

    // 2-stage domain warp for organic, irregular feathery wisps.
    let wx0 = (fbm(ru * 1.7 + 3.1, rv * 1.7 - 1.7, seed ^ 0x11, 3) - 0.5) * 0.34;
    let wy0 = (fbm(ru * 1.7 - 2.3, rv * 1.7 + 4.5, seed ^ 0x29, 3) - 0.5) * 0.34;
    let q_u = ru + wx0;
    let q_v = rv + wy0;
    let wx1 = (fbm(q_u * 3.1 - 1.9, q_v * 3.1 + 2.7, seed ^ 0x53, 3) - 0.5) * 0.20;
    let wy1 = (fbm(q_u * 3.1 + 4.2, q_v * 3.1 - 3.3, seed ^ 0x6b, 3) - 0.5) * 0.20;
    let pu = q_u + wx1;
    let pv = q_v + wy1;

    // Smooth Gaussian bell base + guaranteed-zero outer envelope (zero circular contour).
    let warped_r2 = (u + wx0 * 0.45).powi(2) + (v + wy0 * 0.45).powi(2);
    let gauss = (-warped_r2 * 3.1).exp();
    let outer = 1.0 - smoothstep(0.50, 0.96, r);

    let veil_coarse = fbm(pu * 2.4 + 1.5, pv * 2.4 - 2.5, seed ^ 0xaa, 4);
    let veil_fine = fbm(pu * 4.8 - 3.7, pv * 4.8 + 1.9, seed ^ 0xdd, 3);
    let fbm_mod = (0.48 + 0.42 * veil_coarse + 0.22 * veil_fine).clamp(0.0, 1.05);
    let height = (gauss * outer * fbm_mod).clamp(0.0, 1.0);

    // Wispy breakup/erosion channel: melts outer fringes into delicate translucent filaments.
    let wispy_fbm = fbm(pu * 3.8 - 5.1, pv * 3.8 + 2.7, seed ^ 0xee, 4);
    let core_bias = 1.0 - smoothstep(0.05, 0.94, r);
    let erosion =
        (0.38 * core_bias + 0.62 * wispy_fbm).clamp(0.0, 1.0) * (1.0 - smoothstep(0.84, 0.98, r));

    (height, erosion.clamp(0.0, 1.0))
}

fn generate_atlas_bytes() -> Vec<u8> {
    let size = usize::from(ATLAS_SIZE);
    let mut bytes = vec![0_u8; size * size * 4];
    let inner = (CELL_PX - 2 * MARGIN_PX) as f32;
    let eps = 2.0 / inner;

    for tile in 0..TILE_COUNT {
        let gx = tile % GRID;
        let gy = tile / GRID;
        let ox = gx * CELL_PX;
        let oy = gy * CELL_PX;

        for py in MARGIN_PX..(CELL_PX - MARGIN_PX) {
            let v = ((py - MARGIN_PX) as f32 + 0.5) / inner * 2.0 - 1.0;
            for px in MARGIN_PX..(CELL_PX - MARGIN_PX) {
                let u = ((px - MARGIN_PX) as f32 + 0.5) / inner * 2.0 - 1.0;
                let (h, erosion) = eval_puff(u, v, tile);
                let (hx_p, _) = eval_puff(u + eps, v, tile);
                let (hx_m, _) = eval_puff(u - eps, v, tile);
                let (hy_p, _) = eval_puff(u, v + eps, tile);
                let (hy_m, _) = eval_puff(u, v - eps, tile);

                // Subtle internal FBM density gradients (NOT a strong 3D sphere dome).
                // Note texture V goes downward, so +Y up is -dv.
                let dh_du = (hx_p - hx_m) / (2.0 * eps);
                let dh_dv = (hy_p - hy_m) / (2.0 * eps);
                let nx_raw = -dh_du * 0.34 + u * 0.06;
                let ny_raw = dh_dv * 0.34 - v * 0.06;
                let nz_raw = 1.0_f32;
                let inv_len = 1.0 / (nx_raw * nx_raw + ny_raw * ny_raw + nz_raw * nz_raw).sqrt();
                let nx = nx_raw * inv_len;
                let ny = ny_raw * inv_len;

                // Soft unclipped bell density so edges feather out invisibly.
                let density = h.clamp(0.0, 1.0).powf(0.95) * 0.92;

                let idx = ((oy + py) * size + (ox + px)) * 4;
                bytes[idx] = ((nx * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
                bytes[idx + 1] = ((ny * 0.5 + 0.5).clamp(0.0, 1.0) * 255.0).round() as u8;
                bytes[idx + 2] = (erosion * 255.0).round() as u8;
                bytes[idx + 3] = (density * 255.0).round() as u8;
            }
        }
    }
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn procedural_smoke_atlas_has_clean_borders_normals_and_distinct_tiles() {
        let bytes = atlas_bytes();
        let size = usize::from(ATLAS_SIZE);
        assert_eq!(bytes.len(), size * size * 4);

        // Tile borders (margin pixels) must be completely transparent.
        for tile in 0..TILE_COUNT {
            let ox = (tile % GRID) * CELL_PX;
            let oy = (tile / GRID) * CELL_PX;
            for i in 0..CELL_PX {
                assert_eq!(bytes[(oy * size + ox + i) * 4 + 3], 0);
                assert_eq!(bytes[((oy + CELL_PX - 1) * size + ox + i) * 4 + 3], 0);
                assert_eq!(bytes[((oy + i) * size + ox) * 4 + 3], 0);
                assert_eq!(bytes[((oy + i) * size + ox + CELL_PX - 1) * 4 + 3], 0);
            }
        }

        // Center of tile 0 should have soft, unclipped veil density and subtle internal relief.
        let center_a = bytes[(64 * size + 64) * 4 + 3];
        assert!(
            center_a > 90 && center_a < 252,
            "expected soft unclipped puff center, got {center_a}"
        );
        let mut min_nx = 255_u8;
        let mut max_nx = 0_u8;
        for py in 24..104 {
            for px in 24..104 {
                let nx = bytes[(py * size + px) * 4];
                min_nx = min_nx.min(nx);
                max_nx = max_nx.max(nx);
            }
        }
        let span = max_nx - min_nx;
        assert!(
            span > 20 && span < 190,
            "expected subtle internal FBM normal variation (no harsh sphere), got span {span}"
        );

        // Distinct tiles should not be identical.
        let mut diffs = 0_usize;
        for py in 32..96 {
            for px in 32..96 {
                let a = bytes[(py * size + px) * 4 + 3];
                let b = bytes[(py * size + CELL_PX + px) * 4 + 3];
                if a.abs_diff(b) > 8 {
                    diffs += 1;
                }
            }
        }
        assert!(diffs > 200, "expected distinct puff tiles");
    }
}
