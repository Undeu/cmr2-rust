use image_dds::{ddsfile::Dds, image_from_dds};
use macroquad::prelude::*;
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
    regions: Vec<[Vec2; 2]>,
}

impl TextureMask {
    pub fn load(bytes: &[u8]) -> Result<Self> {
        let image = image_from_dds(&Dds::read(Cursor::new(bytes))?, 0)?;
        let (width, height) = image.dimensions();
        let alpha: Vec<_> = image.pixels().map(|pixel| pixel[3]).collect();
        Ok(Self::from_alpha(width, height, alpha))
    }

    fn from_alpha(width: u32, height: u32, alpha: Vec<u8>) -> Self {
        let mut regions = Vec::new();
        let mut previous = BTreeMap::new();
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
        Self {
            width,
            height,
            alpha,
            regions,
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
}
