use image_dds::{ddsfile::Dds, image_from_dds};
use glam::*;
use crate::gfx::Image;
use std::{collections::BTreeMap, io::Cursor, ops::Range};

use crate::Result;

#[derive(Clone, Copy)]
pub(super) struct TexturedVertex {
    pub position: Vec3,
    pub uv: Vec2,
}

pub(super) struct TextureMask {
    width: u32,
    height: u32,
    alpha: Vec<u8>,
    base_luma: Vec<f32>,
    regions: Vec<[Vec2; 2]>,
    exact_bounds: Option<[Vec2; 2]>,
}

impl TextureMask {
    pub fn load(bytes: &[u8]) -> Result<Self> {
        let (width, height, rgba) = if bytes.starts_with(b"DDS ") {
            let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
            (image.width(), image.height(), image.into_raw())
        } else {
            let image = Image::from_file_with_format(bytes, None)?;
            (u32::from(image.width), u32::from(image.height), image.bytes)
        };
        Ok(Self::from_rgba(width, height, &rgba))
    }

    #[cfg(test)]
    pub fn from_rgba_for_test(width: u32, height: u32, rgba: &[u8]) -> Self {
        Self::from_rgba(width, height, rgba)
    }

    fn from_rgba(width: u32, height: u32, rgba: &[u8]) -> Self {
        let alpha: Vec<u8> = rgba.chunks_exact(4).map(|pixel| pixel[3]).collect();
        let mut mask = Self::from_alpha(width, height, alpha);
        if width > 0 && height > 0 && rgba.len() >= (width * height * 4) as usize {
            let band_rows = (height / 8).clamp(1, height);
            let y_start = height - band_rows;
            let mut base_luma = vec![0.0f32; width as usize];
            for x in 0..width {
                let mut sum = 0.0f32;
                for y in y_start..height {
                    let i = ((y * width + x) * 4) as usize;
                    let r = f32::from(rgba[i]);
                    let g = f32::from(rgba[i + 1]);
                    let b = f32::from(rgba[i + 2]);
                    sum += 0.299 * r + 0.587 * g + 0.114 * b;
                }
                base_luma[x as usize] = sum / band_rows as f32;
            }
            mask.base_luma = base_luma;
        }
        mask
    }

    fn from_alpha(width: u32, height: u32, alpha: Vec<u8>) -> Self {
        let mut min_x = width;
        let mut max_x = 0u32;
        let mut min_y = height;
        let mut max_y = 0u32;
        for y in 0..height {
            let row = (y * width) as usize;
            for x in 0..width {
                if alpha[row + x as usize] >= 128 {
                    min_x = min_x.min(x);
                    max_x = max_x.max(x + 1);
                    min_y = min_y.min(y);
                    max_y = max_y.max(y + 1);
                }
            }
        }
        let exact_bounds = (min_x < max_x && min_y < max_y).then(|| {
            [
                vec2(min_x as f32 / width as f32, min_y as f32 / height as f32),
                vec2(max_x as f32 / width as f32, max_y as f32 / height as f32),
            ]
        });

        let mut regions = Vec::new();
        let mut previous = BTreeMap::new();
        if width <= 16 && height <= 16 {
            let uv = |x: u32, y: u32| vec2(x as f32 / width as f32, y as f32 / height as f32);
            // Merge identical horizontal runs on successive rows before clipping mesh faces.
            for y in 0..height {
                let mut current = BTreeMap::new();
                for run in runs(0..width, |x| alpha[(y * width + x) as usize] >= 128) {
                    let key = (run.start, run.end);
                    let index = *previous.get(&key).unwrap_or(&regions.len());
                    let end = uv(run.end, y + 1);
                    if index == regions.len() {
                        regions.push([uv(run.start, y), end]);
                    } else {
                        regions[index][1] = end;
                    }
                    current.insert(key, index);
                }
                previous = current;
            }
        } else if width > 0 && height > 0 {
            // Coarsen large alpha masks onto a 16x16 grid so foliage/leaf textures do not
            // explode into thousands of 1-texel-tall obstacle triangles while keeping large
            // drive-through openings (gantries, arches) open.
            let gw = width.min(16);
            let gh = height.min(16);
            let uv_x = |gx: u32| (gx * width / gw) as f32 / width as f32;
            let uv_y = |gy: u32| (gy * height / gh) as f32 / height as f32;
            for gy in 0..gh {
                let y0 = gy * height / gh;
                let y1 = ((gy + 1) * height / gh).max(y0 + 1).min(height);
                let mut current = BTreeMap::new();
                for run in runs(0..gw, |gx| {
                    let x0 = gx * width / gw;
                    let x1 = ((gx + 1) * width / gw).max(x0 + 1).min(width);
                    let mut opaque = 0usize;
                    let total = ((y1 - y0) * (x1 - x0)) as usize;
                    for y in y0..y1 {
                        let row = (y * width) as usize;
                        for x in x0..x1 {
                            if alpha[row + x as usize] >= 128 {
                                opaque += 1;
                            }
                        }
                    }
                    opaque * 4 >= total
                }) {
                    let key = (run.start, run.end);
                    let index = *previous.get(&key).unwrap_or(&regions.len());
                    let end = vec2(uv_x(run.end), uv_y(gy + 1));
                    if index == regions.len() {
                        regions.push([vec2(uv_x(run.start), uv_y(gy)), end]);
                    } else {
                        regions[index][1] = end;
                    }
                    current.insert(key, index);
                }
                previous = current;
            }
        }
        Self {
            width,
            height,
            alpha,
            base_luma: Vec::new(),
            regions,
            exact_bounds,
        }
    }

    pub fn clip(&self, triangle: [TexturedVertex; 3], mut emit: impl FnMut([Vec3; 3])) {
        if self.regions.as_slice() == [[Vec2::ZERO, Vec2::ONE]] {
            emit(triangle.map(|vertex| vertex.position));
            return;
        }
        let [a, b, c] = triangle.map(|vertex| vertex.uv);
        let lower = a.min(b).min(c);
        let upper = a.max(b).max(c);
        for &[min, max] in &self.regions {
            if !min.cmple(upper).all() || !max.cmpge(lower).all() {
                continue;
            }
            clip_triangle(triangle, [min, max], &mut emit);
        }
    }

    pub fn clip_bounds(&self, triangle: [TexturedVertex; 3], mut emit: impl FnMut([Vec3; 3])) {
        let Some([min_uv, max_uv]) = self.exact_bounds else {
            return;
        };
        if min_uv == Vec2::ZERO && max_uv == Vec2::ONE {
            emit(triangle.map(|vertex| vertex.position));
            return;
        }
        let [a, b, c] = triangle.map(|vertex| vertex.uv);
        let lower = a.min(b).min(c);
        let upper = a.max(b).max(c);
        if !min_uv.cmple(upper).all() || !max_uv.cmpge(lower).all() {
            return;
        }
        clip_triangle(triangle, [min_uv, max_uv], &mut emit);
    }

    // Base rows of the texture show the trunks before the crowns widen the silhouette.
    pub fn trunk_runs(&self, bottom: f32, u: Vec2) -> Vec<Range<u32>> {
        let bottom = ((bottom * self.height as f32).ceil() as u32).min(self.height);
        let rows = (self.height / 32).clamp(1, bottom.max(1));
        let start = (u.x * self.width as f32).floor() as u32;
        let end = ((u.y * self.width as f32).ceil() as u32).min(self.width);
        runs(start..end, |x| {
            let opaque = (bottom.saturating_sub(rows)..bottom)
                .filter(|&y| self.alpha[(y * self.width + x) as usize] >= 128)
                .count();
            opaque * 2 >= rows as usize
        })
    }

    pub fn vertical_u_bands(&self, u: Vec2) -> Vec<(f32, f32)> {
        if self.width == 0 || self.height == 0 {
            return Vec::new();
        }
        let start = (u.x.clamp(0.0, 1.0) * self.width as f32).floor() as u32;
        let end = ((u.y.clamp(0.0, 1.0) * self.width as f32).ceil() as u32).min(self.width);
        if start >= end {
            return Vec::new();
        }
        runs(start..end, |x| {
            let opaque = (0..self.height)
                .filter(|&y| self.alpha[(y * self.width + x) as usize] >= 128)
                .count();
            opaque * 2 >= self.height as usize
        })
        .into_iter()
        .map(|run| (self.u(run.start), self.u(run.end)))
        .collect()
    }

    pub fn width(&self) -> u32 {
        self.width
    }

    /// Detects vertical trunk columns on opaque forest backdrops using base-band luminance contrast.
    pub fn detect_opaque_trunk_columns(&self, u: Vec2) -> Vec<Range<u32>> {
        if self.base_luma.len() != self.width as usize || self.width < 4 {
            return Vec::new();
        }
        let start = (u.x.clamp(0.0, 1.0) * self.width as f32).floor() as u32;
        let end = ((u.y.clamp(0.0, 1.0) * self.width as f32).ceil() as u32).min(self.width);
        if end.saturating_sub(start) < 4 {
            return Vec::new();
        }
        let slice = &self.base_luma[start as usize..end as usize];
        let mean = slice.iter().sum::<f32>() / slice.len() as f32;
        let variance = slice.iter().map(|&v| (v - mean) * (v - mean)).sum::<f32>() / slice.len() as f32;
        let std_dev = variance.sqrt();
        if std_dev < 8.0 {
            return Vec::new();
        }
        let threshold = mean + 0.85 * std_dev;
        let max_trunk_width = (self.width / 12).max(2);
        runs(start..end, |x| self.base_luma[x as usize] >= threshold)
            .into_iter()
            .filter(|r| {
                let len = r.end - r.start;
                len >= 2 && len <= max_trunk_width
            })
            .collect()
    }

    pub fn u(&self, column: u32) -> f32 {
        column as f32 / self.width as f32
    }
}

fn runs(columns: Range<u32>, occupied: impl Fn(u32) -> bool) -> Vec<Range<u32>> {
    let mut runs = Vec::new();
    let mut first = None;
    for x in columns.clone() {
        match (first, occupied(x)) {
            (None, true) => first = Some(x),
            (Some(start), false) => {
                runs.push(start..x);
                first = None;
            }
            _ => {}
        }
    }
    if let Some(start) = first {
        runs.push(start..columns.end);
    }
    runs
}

fn clip_triangle(
    triangle: [TexturedVertex; 3],
    [min, max]: [Vec2; 2],
    emit: &mut impl FnMut([Vec3; 3]),
) {
    // Clipping a triangle by a rectangle creates at most seven vertices.
    let mut polygon = [triangle[0]; 8];
    polygon[..3].copy_from_slice(&triangle);
    let mut count = 3;
    for (axis, edge, sign) in [
        (0, min.x, 1.0),
        (0, max.x, -1.0),
        (1, min.y, 1.0),
        (1, max.y, -1.0),
    ] {
        let mut output = polygon;
        let mut size = 0;
        let mut previous = polygon[count - 1];
        let mut prior = sign * (previous.uv[axis] - edge);
        for &vertex in &polygon[..count] {
            let distance = sign * (vertex.uv[axis] - edge);
            if (prior < 0.0 && distance > 0.0) || (prior > 0.0 && distance < 0.0) {
                let fraction = prior / (prior - distance);
                output[size] = TexturedVertex {
                    position: previous.position.lerp(vertex.position, fraction),
                    uv: previous.uv.lerp(vertex.uv, fraction),
                };
                size += 1;
            }
            if distance >= 0.0 {
                output[size] = vertex;
                size += 1;
            }
            previous = vertex;
            prior = distance;
        }
        if size < 3 {
            return;
        }
        polygon = output;
        count = size;
    }
    for pair in polygon[1..count].windows(2) {
        emit([polygon[0].position, pair[0].position, pair[1].position]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transparent_texels_leave_a_gap_inside_a_render_triangle() {
        let mask = TextureMask::from_alpha(3, 2, vec![255, 0, 255, 255, 0, 255]);
        let triangle = [Vec2::ZERO, Vec2::X, Vec2::Y].map(|uv| TexturedVertex {
            position: uv.extend(0.0),
            uv,
        });
        let mut faces = Vec::new();
        mask.clip(triangle, |face| faces.push(face));
        assert!(
            faces
                .iter()
                .any(|face| face.iter().any(|point| point.x == 0.0))
        );
        assert!(
            faces
                .iter()
                .any(|face| face.iter().any(|point| point.x == 1.0))
        );
        assert!(faces.iter().all(|face| {
            face.iter().all(|point| point.x <= 0.334) || face.iter().all(|point| point.x >= 0.666)
        }));
    }

    #[test]
    fn clip_bounds_merges_internal_holes_and_trims_outer_margin() {
        // Row 0 is completely transparent (outer top margin); rows 1..2 have an internal hole in column 1.
        let mask = TextureMask::from_alpha(3, 3, vec![0, 0, 0, 255, 0, 255, 255, 0, 255]);
        let quad = [
            [Vec2::ZERO, Vec2::X, Vec2::ONE],
            [Vec2::ZERO, Vec2::ONE, Vec2::Y],
        ];
        let mut faces = Vec::new();
        for tri in quad {
            let textured = tri.map(|uv| TexturedVertex {
                position: uv.extend(0.0),
                uv,
            });
            mask.clip_bounds(textured, |face| faces.push(face));
        }
        assert!(!faces.is_empty());
        // Outer transparent top row (y < 1/3) is trimmed.
        assert!(faces.iter().all(|face| face.iter().all(|p| p.y >= 0.33)));
        // Internal gap in column 1 (x in 1/3..2/3) is bridged into a solid surface.
        let area: f32 = faces
            .iter()
            .map(|&[a, b, c]| (b - a).cross(c - a).length() * 0.5)
            .sum();
        assert!((area - 2.0 / 3.0).abs() < 1e-4, "aire attendue 2/3, obtenue {area}");
    }

    #[test]
    fn coarse_mask_caps_noisy_foliage_regions_and_keeps_arch_opening() {
        // 1. Noisy 256x256 leafy checkerboard would produce thousands of 1-px runs without coarsening.
        let mut noisy = vec![0u8; 256 * 256];
        for y in 0..256 {
            for x in 0..256 {
                if ((x * 7 + y * 13) % 5) < 2 {
                    noisy[y * 256 + x] = 255;
                }
            }
        }
        let mask = TextureMask::from_alpha(256, 256, noisy);
        assert!(
            mask.regions.len() <= 64,
            "coarse mask should cap region count, got {}",
            mask.regions.len()
        );

        // 2. 256x256 gantry/arch with solid left/right pillars and top bar, open middle.
        let mut arch = vec![0u8; 256 * 256];
        for y in 0..256 {
            for x in 0..256 {
                if y < 64 || x < 48 || x >= 208 {
                    arch[y * 256 + x] = 255;
                }
            }
        }
        let arch_mask = TextureMask::from_alpha(256, 256, arch);
        assert!(arch_mask.regions.len() <= 8, "arch regions = {}", arch_mask.regions.len());
        let tri = [Vec2::ZERO, Vec2::X, Vec2::ONE].map(|uv| TexturedVertex {
            position: uv.extend(0.0),
            uv,
        });
        let mut faces = Vec::new();
        arch_mask.clip(tri, |f| faces.push(f));
        // Center point (0.5, 0.75) inside the drive-through opening must not be covered by any triangle.
        let p = vec3(0.5, 0.75, 0.0);
        for [a, b, c] in faces {
            let min = a.min(b).min(c);
            let max = a.max(b).max(c);
            assert!(
                !(p.x > min.x + 1e-3 && p.x < max.x - 1e-3 && p.y > min.y + 1e-3 && p.y < max.y - 1e-3),
                "arch opening blocked by clipped triangle"
            );
        }
    }
}
