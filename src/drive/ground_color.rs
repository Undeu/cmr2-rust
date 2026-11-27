use std::{collections::HashMap, io::Cursor};

use image_dds::{ddsfile::Dds, image_from_dds};
use macroquad::prelude::*;

use super::stage_model::GroundMaterial;
use crate::Result;

const CELL_SIZE: f32 = 16.0;

#[derive(Default)]
pub(super) struct GroundColors {
    faces: Vec<([Vec3; 3], Color)>,
    cells: HashMap<IVec2, Vec<usize>>,
}

fn cell(point: Vec2) -> IVec2 {
    (point / CELL_SIZE).floor().as_ivec2()
}

impl GroundColors {
    pub fn new(materials: &[GroundMaterial]) -> Result<Self> {
        let mut result = Self::default();
        for material in materials.iter().filter(|m| !m.vertices.is_empty()) {
            let pixels = if material.texture.starts_with(b"DDS ") {
                image_from_dds(&Dds::read(Cursor::new(&material.texture))?, 0)?.into_raw()
            } else {
                Image::from_file_with_format(&material.texture, None)?.bytes
            };
            let Some(color) = average(&pixels) else {
                continue;
            };
            for triangle in material.vertices.chunks_exact(3) {
                result.insert(std::array::from_fn(|i| triangle[i].position), color);
            }
        }
        Ok(result)
    }

    fn insert(&mut self, points: [Vec3; 3], color: Color) {
        let [a, b, c] = points.map(|p| p.xz());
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
        self.faces.push((points, color));
    }

    pub fn at(&self, point: Vec3) -> Option<Color> {
        let mut nearest = None;
        // Avoid borrowing the colour of another floor or the underside of a bridge.
        let mut gap = 0.35;
        for &index in self.cells.get(&cell(point.xz()))? {
            let ([a, b, c], color) = self.faces[index];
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
                nearest = Some(color);
            }
        }
        nearest
    }
}

fn average(pixels: &[u8]) -> Option<Color> {
    let mut sum = [0.0_f64; 3];
    let mut weight = 0.0;
    for pixel in pixels.chunks_exact(4) {
        let alpha = f64::from(pixel[3]);
        weight += alpha;
        for i in 0..3 {
            sum[i] += f64::from(pixel[i]) * alpha;
        }
    }
    (weight > 0.0).then(|| {
        Color::new(
            (sum[0] / weight / 255.0) as f32,
            (sum[1] / weight / 255.0) as f32,
            (sum[2] / weight / 255.0) as f32,
            1.0,
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn texture_average_ignores_transparent_pixels() {
        let color = average(&[255, 0, 0, 255, 0, 0, 255, 255, 0, 255, 0, 0]).unwrap();
        assert_eq!(color, Color::new(0.5, 0.0, 0.5, 1.0));
        assert!(average(&[255, 0, 0, 0]).is_none());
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
        assert_eq!(colors.at(Vec3::ZERO), Some(RED));
        assert_eq!(colors.at(Vec3::Y * 4.0), Some(BLUE));
        assert_eq!(colors.at(vec3(1.8, 0.0, 1.8)), None);
        assert_eq!(colors.at(Vec3::Y * 2.0), None);
    }
}
