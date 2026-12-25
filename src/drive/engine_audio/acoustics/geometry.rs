use std::sync::Arc;

use audionimbus as steam;
use glam::Vec3;

use super::super::super::{
    obstacles::{AcousticMaterial, Obstacles},
    terrain::{self, Terrain},
};
use super::{MAX_DELAY, REFERENCE_DISTANCE, SPEED_OF_SOUND};

#[derive(Clone)]
pub(in crate::drive) struct Geometry {
    pub(super) vertices: Arc<[steam::Point]>,
    pub(super) triangles: Arc<[steam::Triangle]>,
    pub(super) materials: Arc<[usize]>,
}

pub(super) const MATERIALS: [steam::Material; 10] = [
    // 0: Gravel
    steam::Material {
        scattering: 0.45,
        ..steam::Material::GRAVEL
    },
    // 1: Grass / mud / soft earth
    steam::Material {
        absorption: [0.45, 0.70, 0.86],
        scattering: 0.65,
        transmission: [0.10, 0.04, 0.02],
    },
    // 2: Asphalt
    steam::Material {
        absorption: [0.05, 0.08, 0.12],
        scattering: 0.15,
        transmission: [0.015, 0.002, 0.001],
    },
    // 3: Snow
    steam::Material {
        absorption: [0.45, 0.75, 0.90],
        scattering: 0.70,
        transmission: [0.08, 0.03, 0.01],
    },
    // 4: Ice / water
    steam::Material {
        absorption: [0.02, 0.03, 0.04],
        scattering: 0.05,
        transmission: [0.02, 0.01, 0.005],
    },
    // 5: Rock / cliff
    steam::Material {
        absorption: [0.04, 0.06, 0.09],
        scattering: 0.35,
        transmission: [0.01, 0.005, 0.002],
    },
    // 6: Wall / masonry / concrete obstacles
    steam::Material {
        scattering: 0.15,
        ..steam::Material::BRICK
    },
    // 7: Wood / tree trunks
    steam::Material {
        absorption: [0.12, 0.15, 0.18],
        scattering: 0.40,
        transmission: [0.08, 0.04, 0.02],
    },
    // 8: Foliage / hedges
    steam::Material {
        absorption: [0.25, 0.55, 0.75],
        scattering: 0.80,
        transmission: [0.65, 0.45, 0.25],
    },
    // 9: Generic fallback
    steam::Material {
        scattering: 0.45,
        ..steam::Material::GENERIC
    },
];

impl Geometry {
    pub fn new(terrain: &Terrain, obstacles: &Obstacles) -> Self {
        let (vertices, faces) = terrain.acoustic_mesh();
        let mut geom_vertices: Vec<steam::Point> = vertices.iter().copied().map(point).collect();
        let mut geom_triangles = Vec::new();
        let mut geom_materials = Vec::new();
        for (indices, surface) in faces {
            let [a, b, c] = indices.map(|i| vertices[i]);
            if (b - a).cross(c - a).length_squared() > 1e-8 {
                let material = match terrain::SurfaceKind::from_id(surface).acoustic_surface() {
                    terrain::AcousticSurface::Gravel => 0,
                    terrain::AcousticSurface::SoftEarth => 1,
                    terrain::AcousticSurface::Asphalt => 2,
                    terrain::AcousticSurface::Snow => 3,
                    terrain::AcousticSurface::IceWater => 4,
                    terrain::AcousticSurface::Rock => 5,
                    terrain::AcousticSurface::Generic => 9,
                };
                geom_triangles.push(steam::Triangle {
                    indices: indices.map(|i| i as i32),
                });
                geom_materials.push(material);
            }
        }
        for (face, kind) in obstacles.acoustic_faces() {
            let index = geom_vertices.len() as i32;
            geom_vertices.extend(face.map(point));
            geom_triangles.push(steam::Triangle::new(index, index + 1, index + 2));
            let material = match kind {
                AcousticMaterial::Wall => 6,
                AcousticMaterial::Wood => 7,
                AcousticMaterial::Foliage => 8,
            };
            geom_materials.push(material);
        }
        Self {
            vertices: Arc::from(geom_vertices),
            triangles: Arc::from(geom_triangles),
            materials: Arc::from(geom_materials),
        }
    }
}

pub(super) fn point(v: Vec3) -> steam::Point {
    steam::Point::new(v.x, v.y, v.z)
}

pub(super) fn distance_gain(distance: f32) -> f32 {
    // Monotone C∞ near-field transition normalized to 1.0 at d = 0 m (~-1.5 dB at 1 m),
    // converging to exact 1/d (-6 dB per doubling) for d >= 4 m, then tapering cleanly to 0.
    let d = distance.max(0.0);
    let spread = (1.0 + d.powi(4)).powf(-0.25);
    let limit = (MAX_DELAY * SPEED_OF_SOUND - d) / (0.15 * MAX_DELAY * SPEED_OF_SOUND);
    spread * limit.clamp(0.0, 1.0)
}

pub(super) fn diffuse_gain(distance: f32) -> f32 {
    // Keep the direct field dominant up close (< 5 m). At distance (20–150 m),
    // the diffuse field takes a larger share while still attenuating with 1/d.
    let d = distance.max(0.0);
    let beyond_near = (d - REFERENCE_DISTANCE * 2.5).max(0.0);
    distance_gain(d) * (0.14 + 0.96 * beyond_near / (beyond_near + 28.0))
}

pub(super) fn direct_gains(output: steam::DirectEffectParams, distance: f32) -> [f32; 3] {
    let distance = distance_gain(distance);
    let visible = output.occlusion.unwrap_or(1.0);
    let air = output.air_absorption.map_or([1.0; 3], |v| v.0);
    let transmission = match output.transmission {
        Some(
            steam::Transmission::FrequencyDependent(v)
            | steam::Transmission::FrequencyIndependent(v),
        ) => v.0,
        None => [0.0; 3],
    };
    // Leave a small amount of low-frequency leakage around obstacles.
    let leakage = [0.28, 0.09, 0.025];
    std::array::from_fn(|i| {
        distance * air[i] * (visible + (1.0 - visible) * transmission[i].max(leakage[i]))
    })
}

pub(super) fn apply_exhaust_occlusion(gains: [f32; 3], occlusion: f32) -> [f32; 3] {
    let occ = occlusion.clamp(0.0, 1.0);
    [
        gains[0] * (1.0 - occ * 0.35),
        gains[1] * (1.0 - occ * 0.72),
        gains[2] * (1.0 - occ * 0.90),
    ]
}
