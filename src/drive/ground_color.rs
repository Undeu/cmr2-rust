use std::{collections::HashMap, io::Cursor};

use glam::*;
use image_dds::{ddsfile::Dds, image_from_dds};

use crate::Result;
use crate::gfx::{Color, Image};
#[cfg(test)]
use crate::gfx::{BLUE, RED};

use super::{
    Tires,
    physics::STEP,
    stage_model::GroundMaterial,
    surface_detail::{
        CalibrationBuilder, MicroSample, SurfaceCalibration, SurfaceDetail, TextureDetailMap,
        evaluate_surface_detail,
    },
    terrain::SurfaceKind,
};

const CELL_SIZE: f32 = 16.0;
const MIP_MAX_DIM: usize = 32;
const VERTICAL_GAP_MAX_M: f32 = 1.15;

#[derive(Clone)]
struct DownsampledTexture {
    width: usize,
    height: usize,
    pixels_linear: Vec<[f32; 3]>,
}

impl DownsampledTexture {
    fn from_rgba(width: usize, height: usize, pixels: &[u8]) -> Option<Self> {
        if width == 0 || height == 0 || pixels.len() < width * height * 4 {
            return None;
        }
        let mut fallback_sum = [0.0_f64; 3];
        let mut fallback_weight = 0.0_f64;
        for px in pixels.chunks_exact(4).take(width * height) {
            let a = f64::from(px[3]);
            if a <= 0.0 {
                continue;
            }
            fallback_weight += a;
            for i in 0..3 {
                fallback_sum[i] += f64::from(srgb_u8_to_linear(px[i])) * a;
            }
        }
        if fallback_weight <= 0.0 {
            return None;
        }
        let fallback = [
            (fallback_sum[0] / fallback_weight) as f32,
            (fallback_sum[1] / fallback_weight) as f32,
            (fallback_sum[2] / fallback_weight) as f32,
        ];

        let gw = width.min(MIP_MAX_DIM).max(1);
        let gh = height.min(MIP_MAX_DIM).max(1);
        if gw == 1 && gh == 1 {
            return Some(Self {
                width: 1,
                height: 1,
                pixels_linear: vec![fallback],
            });
        }

        let mut grid = vec![fallback; gw * gh];
        for gy in 0..gh {
            let y0 = gy * height / gh;
            let y1 = ((gy + 1) * height / gh).max(y0 + 1).min(height);
            for gx in 0..gw {
                let x0 = gx * width / gw;
                let x1 = ((gx + 1) * width / gw).max(x0 + 1).min(width);
                let mut sum = [0.0_f64; 3];
                let mut weight = 0.0_f64;
                for y in y0..y1 {
                    let row = y * width;
                    for x in x0..x1 {
                        let base = (row + x) * 4;
                        let a = f64::from(pixels[base + 3]);
                        if a <= 0.0 {
                            continue;
                        }
                        weight += a;
                        for i in 0..3 {
                            sum[i] += f64::from(srgb_u8_to_linear(pixels[base + i])) * a;
                        }
                    }
                }
                if weight > 0.0 {
                    grid[gy * gw + gx] = [
                        (sum[0] / weight) as f32,
                        (sum[1] / weight) as f32,
                        (sum[2] / weight) as f32,
                    ];
                }
            }
        }

        Some(Self {
            width: gw,
            height: gh,
            pixels_linear: grid,
        })
    }

    #[cfg(test)]
    fn from_solid_color(color: Color) -> Self {
        Self {
            width: 1,
            height: 1,
            pixels_linear: vec![[
                srgb_to_linear(color.r),
                srgb_to_linear(color.g),
                srgb_to_linear(color.b),
            ]],
        }
    }

    fn sample(&self, uv: Vec2) -> Color {
        if self.width == 1 && self.height == 1 {
            return linear_to_srgb_color(self.pixels_linear[0]);
        }
        let u = uv.x.rem_euclid(1.0);
        let v = uv.y.rem_euclid(1.0);
        let fx = u * self.width as f32 - 0.5;
        let fy = v * self.height as f32 - 0.5;
        let x0 = fx.floor() as isize;
        let y0 = fy.floor() as isize;
        let tx = fx - x0 as f32;
        let ty = fy - y0 as f32;

        let ix0 = x0.rem_euclid(self.width as isize) as usize;
        let ix1 = (x0 + 1).rem_euclid(self.width as isize) as usize;
        let iy0 = y0.rem_euclid(self.height as isize) as usize;
        let iy1 = (y0 + 1).rem_euclid(self.height as isize) as usize;

        let c00 = self.pixels_linear[iy0 * self.width + ix0];
        let c10 = self.pixels_linear[iy0 * self.width + ix1];
        let c01 = self.pixels_linear[iy1 * self.width + ix0];
        let c11 = self.pixels_linear[iy1 * self.width + ix1];

        let mut lin = [0.0_f32; 3];
        for i in 0..3 {
            let top = c00[i] + (c10[i] - c00[i]) * tx;
            let bot = c01[i] + (c11[i] - c01[i]) * tx;
            lin[i] = top + (bot - top) * ty;
        }
        linear_to_srgb_color(lin)
    }
}

struct GroundFace {
    positions: [Vec3; 3],
    uvs: [Vec2; 3],
    tex_idx: usize,
}

#[derive(Default)]
pub(super) struct GroundColors {
    textures: Vec<DownsampledTexture>,
    details: Vec<Option<TextureDetailMap>>,
    calibration: SurfaceCalibration,
    faces: Vec<GroundFace>,
    cells: HashMap<IVec2, Vec<usize>>,
}

fn cell(point: Vec2) -> IVec2 {
    (point / CELL_SIZE).floor().as_ivec2()
}

use crate::gfx::color_space::{
    linear_to_srgb_f32 as linear_to_srgb, srgb_u8_to_linear_f32 as srgb_u8_to_linear,
};
#[cfg(test)]
use crate::gfx::color_space::srgb_to_linear_f32 as srgb_to_linear;

fn linear_to_srgb_color(rgb: [f32; 3]) -> Color {
    Color::new(
        linear_to_srgb(rgb[0]),
        linear_to_srgb(rgb[1]),
        linear_to_srgb(rgb[2]),
        1.0,
    )
}

fn decode_texture_rgba(bytes: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    if bytes.starts_with(b"DDS ") {
        let dds = Dds::read(Cursor::new(bytes)).ok()?;
        let img = image_from_dds(&dds, 0).ok()?;
        Some((img.width() as usize, img.height() as usize, img.into_raw()))
    } else {
        let img = Image::from_file_with_format(bytes, None).ok()?;
        Some((usize::from(img.width), usize::from(img.height), img.bytes))
    }
}

/// Computes the average opaque color of a DDS/image texture in linear light and returns it in sRGB.
pub(in crate::drive) fn average_texture_srgb(bytes: &[u8]) -> Option<Color> {
    let (width, height, pixels) = decode_texture_rgba(bytes)?;
    let mut sum = [0.0_f64; 3];
    let mut weight = 0.0_f64;
    for px in pixels.chunks_exact(4).take(width * height) {
        let a = f64::from(px[3]);
        if a <= 0.0 {
            continue;
        }
        weight += a;
        for i in 0..3 {
            sum[i] += f64::from(srgb_u8_to_linear(px[i])) * a;
        }
    }
    if weight <= 0.0 {
        return None;
    }
    Some(linear_to_srgb_color([
        (sum[0] / weight) as f32,
        (sum[1] / weight) as f32,
        (sum[2] / weight) as f32,
    ]))
}

impl GroundColors {
    pub fn new(materials: &[GroundMaterial]) -> Result<Self> {
        let mut result = Self::default();
        for material in materials.iter().filter(|m| !m.vertices.is_empty()) {
            let (width, height, pixels) = if material.texture.starts_with(b"DDS ") {
                let img = image_from_dds(&Dds::read(Cursor::new(&material.texture))?, 0)?;
                (img.width() as usize, img.height() as usize, img.into_raw())
            } else {
                let img = Image::from_file_with_format(&material.texture, None)?;
                (usize::from(img.width), usize::from(img.height), img.bytes)
            };
            let Some(tex) = DownsampledTexture::from_rgba(width, height, &pixels) else {
                continue;
            };
            let detail = TextureDetailMap::from_rgba(width, height, &pixels);
            let tex_idx = result.textures.len();
            result.textures.push(tex);
            result.details.push(detail);
            for triangle in material.vertices.chunks_exact(3) {
                result.insert_face(
                    std::array::from_fn(|i| triangle[i].position),
                    std::array::from_fn(|i| triangle[i].uv),
                    tex_idx,
                );
            }
        }
        Ok(result)
    }

    fn insert_face(&mut self, positions: [Vec3; 3], uvs: [Vec2; 3], tex_idx: usize) {
        let [a, b, c] = positions.map(|p| p.xz());
        let min = cell(a.min(b).min(c));
        let max = cell(a.max(b).max(c));
        for x in min.x..=max.x {
            for z in min.y..=max.y {
                self.cells
                    .entry(ivec2(x, z))
                    .or_default()
                    .push(self.faces.len());
            }
        }
        self.faces.push(GroundFace {
            positions,
            uvs,
            tex_idx,
        });
    }

    #[cfg(test)]
    fn insert(&mut self, points: [Vec3; 3], color: Color) {
        let tex_idx = self.textures.len();
        self.textures.push(DownsampledTexture::from_solid_color(color));
        self.details.push(None);
        self.insert_face(points, [Vec2::ZERO; 3], tex_idx);
    }

    pub fn calibrate_surface_references(&mut self, surface_at: impl Fn(Vec3) -> Option<SurfaceKind>) {
        let mut builder = CalibrationBuilder::default();
        for face in &self.faces {
            let Some(Some(detail)) = self.details.get(face.tex_idx) else {
                continue;
            };
            let [a, b, c] = face.positions;
            let cross = (b - a).cross(c - a);
            let double_area = cross.length();
            if double_area < 2e-4 || (cross.y / double_area).abs() <= 0.7 {
                continue;
            }
            let centroid = (a + b + c) / 3.0;
            let Some(kind) = surface_at(centroid) else {
                continue;
            };
            let uv = (face.uvs[0] + face.uvs[1] + face.uvs[2]) / 3.0;
            let macro_s = detail.sample_macro(uv);
            let micro_s = detail.sample_micro(uv, 0.5);
            builder.add(kind, macro_s.luma, micro_s.rough, double_area * 0.5);
        }
        self.calibration = builder.build();
    }

    #[allow(clippy::too_many_arguments)]
    pub fn sample_surface_detail(
        &self,
        patch_center: Vec3,
        along: Vec3,
        across: Vec3,
        world_velocity: Vec3,
        surface_kind: SurfaceKind,
        wetness: f32,
        tires: Tires,
    ) -> SurfaceDetail {
        let Some(indices) = self.cells.get(&cell(patch_center.xz())) else {
            return SurfaceDetail::NEUTRAL;
        };
        let mut best: Option<(usize, Vec2, Vec2, Vec2, Vec2)> = None;
        let mut gap = VERTICAL_GAP_MAX_M;
        let pt_xz = patch_center.xz();
        let step_xz = world_velocity.xz() * STEP;
        for &index in indices {
            let face = &self.faces[index];
            let [a, b, c] = face.positions;
            let ab = b - a;
            let ac = c - a;
            let area = ab.xz().perp_dot(ac.xz());
            if area.abs() < 0.000001 {
                continue;
            }
            let relative = pt_xz - a.xz();
            let u = relative.perp_dot(ac.xz()) / area;
            let v = ab.xz().perp_dot(relative) / area;
            if u < -0.00001 || v < -0.00001 || u + v > 1.00001 {
                continue;
            }
            let distance = (a.y + u * ab.y + v * ac.y - patch_center.y).abs();
            if distance < gap {
                gap = distance;
                let w0 = (1.0 - u - v).clamp(0.0, 1.0);
                let uv_c = face.uvs[0] * w0
                    + face.uvs[1] * u.clamp(0.0, 1.0)
                    + face.uvs[2] * v.clamp(0.0, 1.0);
                let duv_b = face.uvs[1] - face.uvs[0];
                let duv_c = face.uvs[2] - face.uvs[0];
                let ab_xz = ab.xz();
                let ac_xz = ac.xz();
                let proj = |d: Vec2| {
                    let du = d.perp_dot(ac_xz) / area;
                    let dv = ab_xz.perp_dot(d) / area;
                    let v = duv_b * du + duv_c * dv;
                    if v.length_squared() > 0.25 * 0.25 {
                        v.normalize_or_zero() * 0.25
                    } else {
                        v
                    }
                };
                best = Some((
                    face.tex_idx,
                    uv_c,
                    proj(along.xz()),
                    proj(across.xz()),
                    proj(step_xz),
                ));
            }
        }
        let Some((tex_idx, uv_c, duv_along, duv_across, duv_step)) = best else {
            return SurfaceDetail::NEUTRAL;
        };
        let Some(Some(detail)) = self.details.get(tex_idx) else {
            return SurfaceDetail::NEUTRAL;
        };

        let step_texels = (duv_step * detail.dims()).length();
        let mip_blend = ((step_texels - 1.2) / 3.0).clamp(0.0, 1.0);

        let mut macro_s = detail.sample_macro(uv_c);
        let p_left = detail.sample_macro(uv_c + duv_across * 0.5).paint;
        let p_right = detail.sample_macro(uv_c - duv_across * 0.5).paint;
        macro_s.paint = macro_s.paint.max(p_left).max(p_right);

        let c0 = detail.sample_micro(uv_c, mip_blend);
        let sweep = duv_along + duv_step * 0.5;
        let f_pos = detail.sample_micro(uv_c + sweep, mip_blend);
        let f_neg = detail.sample_micro(uv_c - sweep, mip_blend);
        let l_pos = detail.sample_micro(uv_c + duv_across, mip_blend);
        let l_neg = detail.sample_micro(uv_c - duv_across, mip_blend);
        let micro_s = MicroSample {
            delta: 0.36 * c0.delta + 0.16 * (f_pos.delta + f_neg.delta + l_pos.delta + l_neg.delta),
            rough: 0.36 * c0.rough + 0.16 * (f_pos.rough + f_neg.rough + l_pos.rough + l_neg.rough),
        };
        let lateral_micro_bias = (l_pos.delta - l_neg.delta) * (1.0 - 0.5 * mip_blend);

        evaluate_surface_detail(
            macro_s,
            micro_s,
            lateral_micro_bias,
            surface_kind,
            wetness,
            tires,
            &self.calibration,
        )
    }

    pub fn at(&self, point: Vec3) -> Option<Color> {
        let mut nearest = None;
        // Avoid borrowing the colour of another floor or the underside of a bridge,
        // while tolerating minor HPC-vs-visual mesh height offsets.
        let mut gap = VERTICAL_GAP_MAX_M;
        for &index in self.cells.get(&cell(point.xz()))? {
            let face = &self.faces[index];
            let [a, b, c] = face.positions;
            let ab = b - a;
            let ac = c - a;
            let area = ab.xz().perp_dot(ac.xz());
            if area.abs() < 0.000001 {
                continue;
            }
            let relative = point.xz() - a.xz();
            let u = relative.perp_dot(ac.xz()) / area;
            let v = ab.xz().perp_dot(relative) / area;
            if u < -0.00001 || v < -0.00001 || u + v > 1.00001 {
                continue;
            }
            let distance = (a.y + u * ab.y + v * ac.y - point.y).abs();
            if distance < gap {
                gap = distance;
                let w0 = (1.0 - u - v).clamp(0.0, 1.0);
                let uv = face.uvs[0] * w0 + face.uvs[1] * u.clamp(0.0, 1.0) + face.uvs[2] * v.clamp(0.0, 1.0);
                nearest = Some(self.textures[face.tex_idx].sample(uv));
            }
        }
        nearest
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn texture_average_ignores_transparent_pixels() {
        let tex = DownsampledTexture::from_rgba(
            3,
            1,
            &[255, 0, 0, 255, 0, 0, 255, 255, 0, 255, 0, 0],
        )
        .unwrap();
        // Sample center of texel 2 (transparent green falls back to linear avg of red + blue).
        let color = tex.sample(vec2(5.0 / 6.0, 0.5));
        assert!((color.r - color.b).abs() < 1e-4);
        assert!(color.r > 0.7 && color.g < 1e-4);
        assert!(DownsampledTexture::from_rgba(1, 1, &[255, 0, 0, 0]).is_none());
    }

    #[test]
    fn contact_selects_the_visible_triangle_and_floor() {
        let mut colors = GroundColors::default();
        let triangle = [
            vec3(-2.0, 0.0, -2.0),
            vec3(2.0, 0.0, -2.0),
            vec3(0.0, 0.0, 2.0),
        ];
        colors.insert(triangle, RED);
        colors.insert(triangle.map(|p| p + Vec3::Y * 4.0), BLUE);
        let c0 = colors.at(Vec3::ZERO).unwrap();
        assert!((c0.r - RED.r).abs() < 1e-5 && (c0.g - RED.g).abs() < 1e-5 && (c0.b - RED.b).abs() < 1e-5);
        let c4 = colors.at(Vec3::Y * 4.0).unwrap();
        assert!((c4.r - BLUE.r).abs() < 1e-5 && (c4.g - BLUE.g).abs() < 1e-5 && (c4.b - BLUE.b).abs() < 1e-5);
        assert_eq!(colors.at(vec3(1.8, 0.0, 1.8)), None);
        assert_eq!(colors.at(Vec3::Y * 2.0), None);
    }

    #[test]
    fn uv_sampling_distinguishes_split_texture_regions() {
        // 4x1 texture: left half white snow, right half warm brown gravel.
        let pixels: Vec<u8> = [
            [245, 248, 255, 255],
            [245, 248, 255, 255],
            [130, 82, 42, 255],
            [130, 82, 42, 255],
        ]
        .into_iter()
        .flatten()
        .collect();
        let mut colors = GroundColors::default();
        let tex_idx = colors.textures.len();
        colors
            .textures
            .push(DownsampledTexture::from_rgba(4, 1, &pixels).unwrap());
        colors.insert_face(
            [vec3(-4.0, 0.0, -4.0), vec3(4.0, 0.0, -4.0), vec3(-4.0, 0.0, 4.0)],
            [vec2(0.0, 0.0), vec2(1.0, 0.0), vec2(0.0, 1.0)],
            tex_idx,
        );
        colors.insert_face(
            [vec3(4.0, 0.0, -4.0), vec3(4.0, 0.0, 4.0), vec3(-4.0, 0.0, 4.0)],
            [vec2(1.0, 0.0), vec2(1.0, 1.0), vec2(0.0, 1.0)],
            tex_idx,
        );
        let snow_side = colors.at(vec3(-2.5, 0.0, 0.0)).unwrap();
        let gravel_side = colors.at(vec3(2.5, 0.0, 0.0)).unwrap();
        assert!(snow_side.r > 0.9 && snow_side.b > 0.9);
        assert!(gravel_side.r > 0.45 && gravel_side.r < 0.60 && gravel_side.b < 0.25);
    }
}
