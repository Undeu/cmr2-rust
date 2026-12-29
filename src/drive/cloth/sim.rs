use std::f32::consts::PI;

use glam::*;

use crate::drive::cloth::ClothBannerSpec;
use crate::gfx::GpuVertex;

/// Distance within which sponsor banners animate with subtle wind sway.
const ANIMATE_RADIUS_M: f32 = 220.0;
const CELL_TARGET_M: f32 = 0.50;

#[derive(Clone, Debug)]
pub(crate) struct BannerDrawRange {
    pub texture: Vec<u8>,
    pub index_start: u32,
    pub index_count: u32,
}

struct BannerInstance {
    nx: usize,
    ny: usize,
    vert_start: u32,
    vert_count: u32,
    width: f32,
    rest_center: Vec3,
    rest_radius: f32,
    rest_normal: Vec3,
    phase: f32,

    rest_pos: Vec<Vec3>,
    uvs: Vec<[f32; 2]>,
    pos: Vec<Vec3>,
    normals: Vec<Vec3>,
    aabb_min: Vec3,
    aabb_max: Vec3,
}

impl BannerInstance {
    fn recompute_aabb(&mut self) {
        let mut min_p = Vec3::splat(f32::INFINITY);
        let mut max_p = Vec3::splat(f32::NEG_INFINITY);
        for &p in &self.pos {
            min_p = min_p.min(p);
            max_p = max_p.max(p);
        }
        self.aabb_min = min_p - Vec3::splat(0.15);
        self.aabb_max = max_p + Vec3::splat(0.15);
    }

    fn export_gpu_verts(&mut self, out: &mut [GpuVertex]) {
        let stride = self.nx + 1;
        self.normals.fill(Vec3::ZERO);
        for iy in 0..self.ny {
            for ix in 0..self.nx {
                let i00 = iy * stride + ix;
                let i10 = i00 + 1;
                let i01 = i00 + stride;
                let i11 = i01 + 1;

                let n0 = (self.pos[i10] - self.pos[i00]).cross(self.pos[i01] - self.pos[i00]);
                self.normals[i00] += n0;
                self.normals[i10] += n0;
                self.normals[i01] += n0;

                let n1 = (self.pos[i10] - self.pos[i01]).cross(self.pos[i11] - self.pos[i01]);
                self.normals[i10] += n1;
                self.normals[i01] += n1;
                self.normals[i11] += n1;
            }
        }
        let start = self.vert_start as usize;
        for i in 0..self.pos.len() {
            let p = self.pos[i];
            let norm = self.normals[i].normalize_or_zero();
            let n = if norm.length_squared() > 0.25 {
                norm
            } else {
                self.rest_normal
            };
            self.normals[i] = n;
            out[start + i] = GpuVertex {
                position: [p.x, p.y, p.z],
                uv: self.uvs[i],
                color: [255, 255, 255, 255],
                aux: [0.0; 4],
                normal: [n.x, n.y, n.z],
            };
        }
    }
}

pub(crate) struct BannerSim {
    banners: Vec<BannerInstance>,
    draw_ranges: Vec<BannerDrawRange>,
    indices: Vec<u32>,
    gpu_verts: Vec<GpuVertex>,
    sim_time_s: f32,
}

impl BannerSim {
    pub(in crate::drive) fn build(specs: &[ClothBannerSpec]) -> Option<Self> {
        if specs.is_empty() {
            return None;
        }

        let mut banners = Vec::with_capacity(specs.len());
        let mut draw_ranges = Vec::with_capacity(specs.len());
        let mut indices = Vec::new();
        let mut gpu_verts = Vec::new();

        for spec in specs {
            let [bl, br, tl, tr] = spec.corners;
            let [uv_bl, uv_br, uv_tl, uv_tr] = spec.uvs;
            let center = spec.center();
            let radius = spec
                .corners
                .iter()
                .map(|c| c.distance(center))
                .fold(0.5_f32, f32::max);

            let nx = ((spec.width / CELL_TARGET_M).round() as usize).clamp(6, 14);
            let ny = 3_usize;
            let stride = nx + 1;
            let vert_count = stride * (ny + 1);
            let vert_start = gpu_verts.len() as u32;
            let index_start = indices.len() as u32;

            let right = (br - bl).normalize_or_zero();
            let up = (tl - bl).normalize_or_zero();
            let raw_n = right.cross(up).normalize_or_zero();
            let rest_normal = if raw_n.length_squared() > 0.25 {
                raw_n
            } else if spec._normal.length_squared() > 0.25 {
                spec._normal.normalize()
            } else {
                Vec3::Z
            };

            let mut rest_pos = Vec::with_capacity(vert_count);
            let mut uvs = Vec::with_capacity(vert_count);
            for iy in 0..=ny {
                let v = iy as f32 / ny as f32;
                let left_p = bl.lerp(tl, v);
                let right_p = br.lerp(tr, v);
                let left_uv = uv_bl.lerp(uv_tl, v);
                let right_uv = uv_br.lerp(uv_tr, v);
                for ix in 0..=nx {
                    let u = ix as f32 / nx as f32;
                    rest_pos.push(left_p.lerp(right_p, u));
                    let uv = left_uv.lerp(right_uv, u);
                    uvs.push([uv.x, uv.y]);
                }
            }

            let vid = |ix: usize, iy: usize| iy * stride + ix;
            for iy in 0..ny {
                for ix in 0..nx {
                    let i00 = (vert_start as usize + vid(ix, iy)) as u32;
                    let i10 = (vert_start as usize + vid(ix + 1, iy)) as u32;
                    let i01 = (vert_start as usize + vid(ix, iy + 1)) as u32;
                    let i11 = (vert_start as usize + vid(ix + 1, iy + 1)) as u32;
                    indices.extend_from_slice(&[i00, i10, i01, i10, i11, i01]);
                }
            }

            let phase = (center.x * 0.37 + center.z * 0.61) % (2.0 * PI);
            let pos = rest_pos.clone();
            let normals = vec![rest_normal; vert_count];
            let index_count = (nx * ny * 6) as u32;

            let mut inst = BannerInstance {
                nx,
                ny,
                vert_start,
                vert_count: vert_count as u32,
                width: spec.width,
                rest_center: center,
                rest_radius: radius,
                rest_normal,
                phase,
                rest_pos,
                uvs,
                pos,
                normals,
                aabb_min: Vec3::ZERO,
                aabb_max: Vec3::ZERO,
            };
            inst.recompute_aabb();

            let start_len = gpu_verts.len();
            gpu_verts.resize(
                start_len + vert_count,
                GpuVertex {
                    position: [0.0; 3],
                    uv: [0.0; 2],
                    color: [255, 255, 255, 255],
                    aux: [0.0; 4],
                    normal: [0.0, 1.0, 0.0],
                },
            );
            inst.export_gpu_verts(&mut gpu_verts);

            draw_ranges.push(BannerDrawRange {
                texture: spec.texture.clone(),
                index_start,
                index_count,
            });
            banners.push(inst);
        }

        Some(Self {
            banners,
            draw_ranges,
            indices,
            gpu_verts,
            sim_time_s: 0.0,
        })
    }

    pub fn draw_ranges(&self) -> &[BannerDrawRange] {
        &self.draw_ranges
    }

    pub fn gpu_verts(&self) -> &[GpuVertex] {
        &self.gpu_verts
    }

    pub fn indices(&self) -> &[u32] {
        &self.indices
    }

    pub fn banner_bounds(&self, idx: usize) -> (Vec3, Vec3) {
        let b = &self.banners[idx];
        (b.aabb_min, b.aabb_max)
    }

    pub fn reset(&mut self) -> (u32, u32) {
        self.sim_time_s = 0.0;
        for b in &mut self.banners {
            b.pos.copy_from_slice(&b.rest_pos);
            b.recompute_aabb();
            b.export_gpu_verts(&mut self.gpu_verts);
        }
        (0, self.gpu_verts.len() as u32)
    }

    /// Gently animates all sponsor banners within `ANIMATE_RADIUS_M` with a subtle wind sway.
    /// Left and right vertical edges remain strictly fixed to their stakes.
    /// Returns a single coalesced vertex range `(start, count)` covering all updated banners,
    /// so callers issue at most one GPU buffer upload per frame.
    pub(in crate::drive) fn step(&mut self, dt: f32, focus_pos: Vec3) -> Option<(u32, u32)> {
        let dt = dt.clamp(0.0, 1.0 / 30.0);
        if dt <= 1e-6 {
            return None;
        }
        self.sim_time_s += dt;
        let t = self.sim_time_s;
        let mut dirty_start = u32::MAX;
        let mut dirty_end = 0u32;

        for b in &mut self.banners {
            let dist = b.rest_center.distance(focus_pos) - b.rest_radius;
            if dist > ANIMATE_RADIUS_M {
                continue;
            }
            let stride = b.nx + 1;
            let sag_amp = 0.012 * b.width.min(8.0);
            for iy in 0..=b.ny {
                let v = iy as f32 / b.ny as f32;
                for ix in 0..=b.nx {
                    let i = iy * stride + ix;
                    let u = ix as f32 / b.nx as f32;
                    let env = (PI * u).sin();
                    let sag = -sag_amp * env * (1.0 - 0.3 * v);
                    let wave = env
                        * (0.016 * (u * 3.5 - t * 1.4 + b.phase).sin()
                            + 0.004 * (u * 6.5 - t * 2.3 + b.phase * 1.3).sin());
                    b.pos[i] = b.rest_pos[i] + Vec3::Y * sag + b.rest_normal * wave;
                }
            }
            b.export_gpu_verts(&mut self.gpu_verts);
            dirty_start = dirty_start.min(b.vert_start);
            dirty_end = dirty_end.max(b.vert_start + b.vert_count);
        }

        (dirty_end > dirty_start).then_some((dirty_start, dirty_end - dirty_start))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wind_sway_keeps_edges_pinned_and_bounded() {
        let spec = ClothBannerSpec {
            texture: Vec::new(),
            _texture_name: "ban_test".into(),
            corners: [
                Vec3::new(-2.5, 0.2, 0.0),
                Vec3::new(2.5, 0.2, 0.0),
                Vec3::new(-2.5, 1.3, 0.0),
                Vec3::new(2.5, 1.3, 0.0),
            ],
            uvs: [
                Vec2::new(0.0, 1.0),
                Vec2::new(1.0, 1.0),
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 0.0),
            ],
            _normal: Vec3::Z,
            width: 5.0,
            height: 1.1,
        };
        let mut sim = BannerSim::build(&[spec]).expect("sim built");
        for _ in 0..120 {
            sim.step(1.0 / 60.0, Vec3::ZERO);
        }
        let b = &sim.banners[0];
        let stride = b.nx + 1;
        for iy in 0..=b.ny {
            let left = iy * stride;
            let right = left + b.nx;
            assert!(b.pos[left].distance(b.rest_pos[left]) < 1e-5);
            assert!(b.pos[right].distance(b.rest_pos[right]) < 1e-5);
        }
        let max_disp = b
            .pos
            .iter()
            .zip(b.rest_pos.iter())
            .map(|(p, r)| p.distance(*r))
            .fold(0.0_f32, f32::max);
        assert!(max_disp > 0.005 && max_disp < 0.12, "unexpected max_disp={max_disp}");
    }

    #[test]
    fn step_coalesces_dirty_range_to_animated_banners() {
        let make_spec = |x: f32| ClothBannerSpec {
            texture: Vec::new(),
            _texture_name: "ban_test".into(),
            corners: [
                Vec3::new(x - 2.5, 0.2, 0.0),
                Vec3::new(x + 2.5, 0.2, 0.0),
                Vec3::new(x - 2.5, 1.3, 0.0),
                Vec3::new(x + 2.5, 1.3, 0.0),
            ],
            uvs: [
                Vec2::new(0.0, 1.0),
                Vec2::new(1.0, 1.0),
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 0.0),
            ],
            _normal: Vec3::Z,
            width: 5.0,
            height: 1.1,
        };
        let specs = [
            make_spec(0.0),
            make_spec(10.0),
            make_spec(ANIMATE_RADIUS_M + 200.0),
        ];
        let mut sim = BannerSim::build(&specs).expect("sim built");
        let expected_count = sim.banners[0].vert_count + sim.banners[1].vert_count;

        assert_eq!(sim.step(1.0 / 60.0, Vec3::ZERO), Some((0, expected_count)));
        assert_eq!(
            sim.step(1.0 / 60.0, Vec3::new(0.0, 0.0, ANIMATE_RADIUS_M + 500.0)),
            None
        );
    }
}
