use glam::{IVec2, Vec2, Vec3, Vec3Swizzles, vec2};

use crate::gfx::{HEIGHT_RING_DIM, HEIGHT_RING_SPAN_M, HeightRingRect};

use super::super::terrain::Terrain;

const DIM: i32 = HEIGHT_RING_DIM as i32;
pub(super) const CELL_SIZE_M: f32 = HEIGHT_RING_SPAN_M / HEIGHT_RING_DIM as f32;
const NO_GROUND_REL_Y: f32 = -1000.0;
const BASE_Y_RECENTER_M: f32 = 32.0;

/// Converts an `f32` value to IEEE 754 binary16 (`u16`), flushing NaN to 0 and clamping Inf.
#[inline]
pub(super) fn f32_to_f16(value: f32) -> u16 {
    if !value.is_finite() {
        if value.is_nan() {
            return 0;
        }
        return if value.is_sign_negative() {
            0xFBFF // -65504.0
        } else {
            0x7BFF // +65504.0
        };
    }
    let clamped = value.clamp(-65504.0, 65504.0);
    let bits = clamped.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xFF) as i32;
    let mant = bits & 0x007F_FFFF;

    if exp == 0 {
        return sign;
    }
    let new_exp = exp - 127 + 15;
    if new_exp >= 31 {
        return sign | 0x7BFF;
    }
    if new_exp <= 0 {
        if new_exp < -10 {
            return sign;
        }
        let shifted = (mant | 0x0080_0000) >> (14 - new_exp);
        let round = ((mant | 0x0080_0000) >> (13 - new_exp)) & 1;
        return sign | ((shifted + round) as u16);
    }
    let h_mant = mant >> 13;
    let round = (mant >> 12) & 1;
    let packed = ((new_exp as u32) << 10) + h_mant + round;
    sign | (packed.min(0x7BFF) as u16)
}

#[cfg(test)]
pub(super) fn f16_to_f32(bits: u16) -> f32 {
    let sign = u32::from(bits & 0x8000) << 16;
    let exp = ((bits >> 10) & 0x1F) as i32;
    let mant = u32::from(bits & 0x03FF);
    if exp == 0 {
        if mant == 0 {
            return f32::from_bits(sign);
        }
        let mut m = mant;
        let mut e = -14;
        while (m & 0x0400) == 0 {
            m <<= 1;
            e -= 1;
        }
        m &= 0x03FF;
        let f_exp = ((e + 127) as u32) << 23;
        return f32::from_bits(sign | f_exp | (m << 13));
    }
    if exp == 31 {
        return f32::from_bits(sign | 0x7F80_0000 | (mant << 13));
    }
    let f_exp = ((exp - 15 + 127) as u32) << 23;
    f32::from_bits(sign | f_exp | (mant << 13))
}

#[inline]
pub(super) fn pack_ground_rgb333(r: f32, g: f32, b: f32) -> f32 {
    let ri = (r.clamp(0.0, 1.0) * 7.0).round() as u32;
    let gi = (g.clamp(0.0, 1.0) * 7.0).round() as u32;
    let bi = (b.clamp(0.0, 1.0) * 7.0).round() as u32;
    ((ri << 6) | (gi << 3) | bi) as f32
}

pub(super) struct TerrainHeightRing {
    origin_cell: IVec2,
    base_y: f32,
    initialized: bool,
    last_center_xz: Vec2,
    texels: Vec<[u16; 4]>,
    #[cfg(test)]
    pub(super) last_updated_cells: usize,
}

impl Default for TerrainHeightRing {
    fn default() -> Self {
        let sentinel = f32_to_f16(NO_GROUND_REL_Y);
        Self {
            origin_cell: IVec2::ZERO,
            base_y: 0.0,
            initialized: false,
            last_center_xz: Vec2::ZERO,
            texels: vec![[sentinel, 0, 0, 0]; (DIM * DIM) as usize],
            #[cfg(test)]
            last_updated_cells: 0,
        }
    }
}

impl TerrainHeightRing {
    pub(super) fn reset(&mut self) {
        self.initialized = false;
        #[cfg(test)]
        {
            self.last_updated_cells = 0;
        }
    }

    pub(super) fn center_xz(&self) -> Vec2 {
        self.last_center_xz
    }

    pub(super) fn base_y(&self) -> f32 {
        self.base_y
    }

    /// Incrementally updates only the newly exposed toroidal bands of the 256×256 height ring.
    pub(super) fn update(&mut self, center_pos: Vec3, terrain: &Terrain) -> Vec<HeightRingRect> {
        let new_center_cell = (center_pos.xz() / CELL_SIZE_M).floor().as_ivec2();
        let half = DIM / 2;
        let new_origin = new_center_cell - IVec2::splat(half);
        self.last_center_xz = (new_center_cell.as_vec2() + Vec2::splat(0.5)) * CELL_SIZE_M;

        #[cfg(test)]
        {
            self.last_updated_cells = 0;
        }

        let need_full = !self.initialized
            || (center_pos.y - self.base_y).abs() > BASE_Y_RECENTER_M
            || (new_origin.x - self.origin_cell.x).abs() >= DIM
            || (new_origin.y - self.origin_cell.y).abs() >= DIM;

        if need_full {
            self.base_y = center_pos.y;
            self.origin_cell = new_origin;
            self.initialized = true;
            let rect = self.fill_world_rect(
                new_origin.x,
                new_origin.x + DIM,
                new_origin.y,
                new_origin.y + DIM,
                center_pos.y,
                terrain,
            );
            return rect;
        }

        let dx = new_origin.x - self.origin_cell.x;
        let dz = new_origin.y - self.origin_cell.y;
        if dx == 0 && dz == 0 {
            return Vec::new();
        }

        let mut rects = Vec::with_capacity(4);
        let old_origin = self.origin_cell;
        self.origin_cell = new_origin;

        // Newly exposed columns.
        if dx > 0 {
            let x0 = old_origin.x + DIM;
            let x1 = new_origin.x + DIM;
            rects.extend(self.fill_world_rect(
                x0,
                x1,
                new_origin.y,
                new_origin.y + DIM,
                center_pos.y,
                terrain,
            ));
        } else if dx < 0 {
            let x0 = new_origin.x;
            let x1 = old_origin.x;
            rects.extend(self.fill_world_rect(
                x0,
                x1,
                new_origin.y,
                new_origin.y + DIM,
                center_pos.y,
                terrain,
            ));
        }

        // Newly exposed rows (excluding columns already refreshed above).
        let rx0 = if dx > 0 {
            new_origin.x
        } else if dx < 0 {
            old_origin.x
        } else {
            new_origin.x
        };
        let rx1 = if dx > 0 {
            old_origin.x + DIM
        } else if dx < 0 {
            new_origin.x + DIM
        } else {
            new_origin.x + DIM
        };
        if dz > 0 && rx1 > rx0 {
            let z0 = old_origin.y + DIM;
            let z1 = new_origin.y + DIM;
            rects.extend(self.fill_world_rect(rx0, rx1, z0, z1, center_pos.y, terrain));
        } else if dz < 0 && rx1 > rx0 {
            let z0 = new_origin.y;
            let z1 = old_origin.y;
            rects.extend(self.fill_world_rect(rx0, rx1, z0, z1, center_pos.y, terrain));
        }

        rects
    }

    fn fill_world_rect(
        &mut self,
        x0: i32,
        x1: i32,
        z0: i32,
        z1: i32,
        ref_y: f32,
        terrain: &Terrain,
    ) -> Vec<HeightRingRect> {
        let mut out = Vec::new();
        for (tx0, tw, wx_base) in split_toroidal_range(x0, x1) {
            for (tz0, th, wz_base) in split_toroidal_range(z0, z1) {
                let mut data = Vec::with_capacity((tw * th * 8) as usize);
                for lz in 0..th {
                    let wz = wz_base + lz as i32;
                    let tz = tz0 + lz;
                    let world_z = (wz as f32 + 0.5) * CELL_SIZE_M;
                    for lx in 0..tw {
                        let wx = wx_base + lx as i32;
                        let tx = tx0 + lx;
                        let world_x = (wx as f32 + 0.5) * CELL_SIZE_M;
                        let texel = if let Some(ground) =
                            terrain.ground(vec2(world_x, world_z), ref_y + 1.5)
                        {
                            let rel_y = (ground.height - self.base_y).clamp(-64.0, 64.0);
                            let packed_rgb = terrain
                                .ground_colors
                                .at(Vec3::new(world_x, ground.height, world_z))
                                .map_or(0.0, |c| pack_ground_rgb333(c.r, c.g, c.b));
                            [
                                f32_to_f16(rel_y),
                                f32_to_f16(ground.normal.x),
                                f32_to_f16(ground.normal.z),
                                f32_to_f16(packed_rgb),
                            ]
                        } else {
                            [f32_to_f16(NO_GROUND_REL_Y), 0, 0, 0]
                        };
                        self.texels[(tz * HEIGHT_RING_DIM + tx) as usize] = texel;
                        for half in texel {
                            data.extend_from_slice(&half.to_le_bytes());
                        }
                        #[cfg(test)]
                        {
                            self.last_updated_cells += 1;
                        }
                    }
                }
                out.push(HeightRingRect {
                    x: tx0,
                    y: tz0,
                    width: tw,
                    height: th,
                    data,
                });
            }
        }
        out
    }

    #[cfg(test)]
    pub(super) fn sample_texel(&self, world_xz: Vec2) -> [f32; 4] {
        let cell = (world_xz / CELL_SIZE_M).floor().as_ivec2();
        let tx = cell.x.rem_euclid(DIM) as u32;
        let tz = cell.y.rem_euclid(DIM) as u32;
        let raw = self.texels[(tz * HEIGHT_RING_DIM + tx) as usize];
        [
            f16_to_f32(raw[0]),
            f16_to_f32(raw[1]),
            f16_to_f32(raw[2]),
            f16_to_f32(raw[3]),
        ]
    }
}

/// Splits a world cell interval `[start, end)` (length <= DIM) into 1 or 2 contiguous `[0, DIM)` texel spans.
fn split_toroidal_range(start: i32, end: i32) -> Vec<(u32, u32, i32)> {
    if end <= start {
        return Vec::new();
    }
    let len = (end - start).min(DIM);
    let t0 = start.rem_euclid(DIM);
    if t0 + len <= DIM {
        vec![(t0 as u32, len as u32, start)]
    } else {
        let first_len = DIM - t0;
        let second_len = len - first_len;
        vec![
            (t0 as u32, first_len as u32, start),
            (0, second_len as u32, start + first_len),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_slope_terrain(slope_x: f32, base_h: f32) -> Terrain {
        let s = 200.0;
        let verts = vec![
            Vec3::new(-s, base_h - slope_x * s, -s),
            Vec3::new(s, base_h + slope_x * s, -s),
            Vec3::new(-s, base_h - slope_x * s, s),
            Vec3::new(s, base_h + slope_x * s, s),
        ];
        Terrain::from_geometry(verts, [(13, vec![[0, 2, 1], [1, 2, 3]])])
    }

    #[test]
    fn f16_round_trip_is_accurate_for_heights_and_normals() {
        for v in [0.0_f32, 0.25, -0.5, 1.25, -12.5, 31.75, 511.0, -1000.0] {
            let decoded = f16_to_f32(f32_to_f16(v));
            let tol = if v.abs() > 100.0 { 1.0 } else { 0.05 };
            assert!(
                (decoded - v).abs() <= tol,
                "f16 mismatch for {v}: got {decoded}"
            );
        }
        assert_eq!(f32_to_f16(f32::NAN), 0);
    }

    #[test]
    fn height_ring_updates_incrementally_and_handles_negative_wrap_and_altitude() {
        let terrain = flat_slope_terrain(0.05, 120.0);
        let mut ring = TerrainHeightRing::default();

        // Initial fill updates the full 256×256 ring.
        let r0 = ring.update(Vec3::new(-2.0, 120.0, -3.1), &terrain);
        assert!(!r0.is_empty());
        assert_eq!(ring.last_updated_cells, (DIM * DIM) as usize);
        let t = ring.sample_texel(vec2(10.0, -5.0));
        let expected_y = 120.0 + 0.05 * 10.0;
        assert!((ring.base_y() + t[0] - expected_y).abs() < 0.08);
        assert!(t[1] < 0.0, "positive +X slope should have negative normal.x");

        // No cell change -> zero uploads.
        let r1 = ring.update(Vec3::new(-2.05, 120.0, -3.15), &terrain);
        assert!(r1.is_empty());
        assert_eq!(ring.last_updated_cells, 0);

        // Shift by 2 cells in +X -> only 2 × 256 cells updated!
        let r2 = ring.update(Vec3::new(-2.0 + 2.0 * CELL_SIZE_M, 120.0, -3.1), &terrain);
        assert!(!r2.is_empty());
        assert_eq!(ring.last_updated_cells, (2 * DIM) as usize);

        // Large vertical climb (>32m) recenters base_y and rebuilds cleanly.
        let high_terrain = flat_slope_terrain(0.0, 200.0);
        let r3 = ring.update(Vec3::new(0.0, 200.0, 0.0), &high_terrain);
        assert!(!r3.is_empty());
        assert_eq!(ring.last_updated_cells, (DIM * DIM) as usize);
        assert!((ring.base_y() - 200.0).abs() < 1e-4);

        // Reset invalidates initialized flag.
        ring.reset();
        let r4 = ring.update(Vec3::new(0.0, 200.0, 0.0), &high_terrain);
        assert!(!r4.is_empty());
        assert_eq!(ring.last_updated_cells, (DIM * DIM) as usize);
    }
}
