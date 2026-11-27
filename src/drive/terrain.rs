use macroquad::prelude::*;
use std::collections::HashMap;

use crate::{CollisionMesh, Result};

use super::{
    obstacles::{ParticleHit, Triangle},
    track_to_world,
};

const CELL_SIZE: f32 = 16.0;
pub(super) const ASPHALT: u16 = 256;
pub(super) const PACKED_SNOW: u16 = 257;
pub(super) const ICE: u16 = 258;
pub(super) const SNOW_BANK: u16 = 259;
pub(super) const SNOW_FIELD: u16 = 260;
pub(super) const SNOW_SCRUB: u16 = 261;
pub(super) const ROCK: u16 = 262;
pub(super) const GRAINY_SNOW: u16 = 263;
pub(super) const SHALLOW_WATER: u16 = 264;
pub(super) const MUD: u16 = 265;
pub(super) const DEEP_WATER: u16 = 266;

pub(super) struct Terrain {
    pub ground_colors: super::ground_color::GroundColors,
    vertices: Vec<Vec3>,
    faces: Vec<Face>,
    cells: HashMap<IVec2, Vec<usize>>,
}

struct Face {
    indices: [usize; 3],
    surface: u16,
    triangle: Option<Triangle>,
}

#[derive(Clone, Copy)]
pub(super) struct Ground {
    pub height: f32,
    pub normal: Vec3,
    pub surface: u16,
}

pub(super) fn is_road(surface: u16) -> bool {
    matches!(
        surface,
        ASPHALT
            | PACKED_SNOW
            | GRAINY_SNOW
            | ICE
            | SHALLOW_WATER
            | MUD
            | DEEP_WATER
            | 13
            | 19
            | 22
            | 26
            | 32
            | 38
            | 47
            | 50
    )
}

fn cell(point: Vec2) -> IVec2 {
    (point / CELL_SIZE).floor().as_ivec2()
}

impl Terrain {
    #[cfg(feature = "acoustics")]
    pub fn acoustic_mesh(&self) -> (&[Vec3], impl Iterator<Item = ([usize; 3], u16)> + '_) {
        (
            &self.vertices,
            self.faces.iter().map(|face| (face.indices, face.surface)),
        )
    }

    pub fn new(mesh: CollisionMesh) -> Self {
        // The HPC OBJ already has the simulation's handedness. Bring Z-up back to Y-up.
        let vertices: Vec<_> = mesh
            .vertices
            .into_iter()
            .map(|[x, y, z]| vec3(x as f32, z as f32, -y as f32))
            .collect();
        Self::from_geometry(vertices, mesh.surfaces)
    }

    pub fn from_geometry(
        vertices: Vec<Vec3>,
        surfaces: impl IntoIterator<Item = (u16, Vec<[usize; 3]>)>,
    ) -> Self {
        let mut faces = Vec::new();
        let mut cells: HashMap<IVec2, Vec<usize>> = HashMap::new();
        for (surface, triangles) in surfaces {
            for indices in triangles {
                let [a, b, c] = indices.map(|index| vertices[index].xz());
                let min = cell(a.min(b).min(c));
                let max = cell(a.max(b).max(c));
                for x in min.x..=max.x {
                    for z in min.y..=max.y {
                        cells.entry(ivec2(x, z)).or_default().push(faces.len());
                    }
                }
                faces.push(Face {
                    indices,
                    surface,
                    triangle: Triangle::new(indices.map(|index| vertices[index])),
                });
            }
        }
        Self {
            ground_colors: Default::default(),
            vertices,
            faces,
            cells,
        }
    }

    pub fn cast_particle(&self, from: Vec3, to: Vec3) -> Option<ParticleHit> {
        let min = from.xz().min(to.xz());
        let first_cell = cell(min);
        let last_cell = cell(from.xz().max(to.xz()));
        let mut first = None;
        for x in first_cell.x..=last_cell.x {
            for z in first_cell.y..=last_cell.y {
                let current = ivec2(x, z);
                let Some(indices) = self.cells.get(&current) else {
                    continue;
                };
                for &index in indices {
                    let face = &self.faces[index];
                    if first_cell != last_cell {
                        let [a, b, c] = face.indices.map(|i| self.vertices[i].xz());
                        if cell(min.max(a.min(b).min(c))) != current {
                            continue;
                        }
                    }
                    ParticleHit::keep_first(
                        &mut first,
                        face.triangle
                            .as_ref()
                            .and_then(|t| t.particle_hit(from, to)),
                    );
                }
            }
        }
        first
    }

    pub fn ground(&self, point: Vec2, reference_height: f32) -> Option<Ground> {
        let mut nearest = None;
        let mut gap = f32::INFINITY;
        for &index in self.cells.get(&cell(point))? {
            let face = &self.faces[index];
            let [a, b, c] = face.indices.map(|index| self.vertices[index]);
            let ab = b - a;
            let ac = c - a;
            let relative = point - a.xz();
            let area = ab.xz().perp_dot(ac.xz());
            if area.abs() < 0.001 {
                continue;
            }
            let u = relative.perp_dot(ac.xz()) / area;
            let v = ab.xz().perp_dot(relative) / area;
            if u < -0.00001 || v < -0.00001 || u + v > 1.00001 {
                continue;
            }
            let height = a.y + u * ab.y + v * ac.y;
            let distance = (height - reference_height).abs();
            if distance < gap {
                let normal = ab.cross(ac).normalize();
                gap = distance;
                nearest = Some(Ground {
                    height,
                    normal: normal * normal.y.signum(),
                    surface: face.surface,
                });
            }
        }
        nearest
    }
}

pub(super) fn start_pose(start: &[u8]) -> Result<(Vec3, f32)> {
    if start.len() != 48 {
        return Err("Bloc de départ BSP inattendu".into());
    }
    let fixed = |offset| -> Result<f32> {
        Ok(i32::from_le_bytes(crate::field(start, offset)?) as f32 / 65536.0)
    };
    // The PC BSP contains a basis followed by the world-space start position.
    let forward = track_to_world(vec3(fixed(24)?, 0.0, fixed(32)?));
    if (forward.length_squared() - 1.0).abs() > 0.01 {
        return Err("Direction de départ BSP invalide".into());
    }
    Ok((
        track_to_world(vec3(fixed(36)?, fixed(40)?, fixed(44)?)),
        forward.x.atan2(forward.z),
    ))
}
