use glam::*;
use serde::Deserialize;
use std::{
    collections::{HashMap, HashSet},
    ops::RangeInclusive,
};

use crate::{CollisionMesh, Result};

use super::{
    footprint::{OUTLINE_POINTS, PressureIntegral, PressureShape, SurfaceShares},
    obstacles::{ParticleHit, Triangle},
    track_to_world,
};

const CELL_SIZE: f32 = 16.0;
const PATCH_PLANE_TOLERANCE_M: f32 = 0.012;
pub(super) const GRAVEL_ROAD_A: u16 = 13;
pub(super) const GRAVEL_ROAD_B: u16 = 19;
pub(super) const GRASS_VERGE_A: u16 = 21;
pub(super) const GRASS_VERGE_B: u16 = 22;
pub(super) const SOIL_SHOULDER_A: u16 = 26;
pub(super) const GRASS_VERGE_C: u16 = 32;
pub(super) const SOIL_GRASS_EDGE_A: u16 = 38;
pub(super) const SOIL_SHOULDER_B: u16 = 46;
pub(super) const SOIL_SHOULDER_C: u16 = 47;
pub(super) const SOIL_GRASS_EDGE_B: u16 = 48;
pub(super) const SOIL_SHOULDER_D: u16 = 50;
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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum SurfaceKind {
    Asphalt,
    Road,
    Gravel,
    Soil,
    SoilGrassEdge,
    Grass,
    Rock,
    PackedSnow,
    GrainySnow,
    Ice,
    SnowBank,
    SnowField,
    SnowScrub,
    Mud,
    ShallowWater,
    DeepWater,
    Default,
}

impl SurfaceKind {
    /// Maps legacy Finland 1 / PC HPC numeric surface IDs to semantic `SurfaceKind`s.
    pub fn from_id(id: u16) -> Self {
        match id {
            ASPHALT => Self::Asphalt,
            GRAVEL_ROAD_A | GRAVEL_ROAD_B => Self::Gravel,
            SOIL_SHOULDER_A | SOIL_SHOULDER_B | SOIL_SHOULDER_C | SOIL_SHOULDER_D => Self::Soil,
            SOIL_GRASS_EDGE_A | SOIL_GRASS_EDGE_B => Self::SoilGrassEdge,
            GRASS_VERGE_A | GRASS_VERGE_B | GRASS_VERGE_C => Self::Grass,
            PACKED_SNOW => Self::PackedSnow,
            GRAINY_SNOW => Self::GrainySnow,
            ICE => Self::Ice,
            SNOW_BANK => Self::SnowBank,
            SNOW_FIELD => Self::SnowField,
            SNOW_SCRUB => Self::SnowScrub,
            ROCK => Self::Rock,
            MUD => Self::Mud,
            SHALLOW_WATER => Self::ShallowWater,
            DEEP_WATER => Self::DeepWater,
            _ => Self::Default,
        }
    }

    pub fn id_from_name(name: &str) -> Option<u16> {
        match name {
            "gravel_road_a" => Some(GRAVEL_ROAD_A),
            "gravel_road_b" => Some(GRAVEL_ROAD_B),
            "grass_verge_a" => Some(GRASS_VERGE_A),
            "grass_verge_b" => Some(GRASS_VERGE_B),
            "soil_shoulder_a" => Some(SOIL_SHOULDER_A),
            "grass_verge_c" => Some(GRASS_VERGE_C),
            "soil_grass_edge_a" => Some(SOIL_GRASS_EDGE_A),
            "soil_shoulder_b" => Some(SOIL_SHOULDER_B),
            "soil_shoulder_c" => Some(SOIL_SHOULDER_C),
            "soil_grass_edge_b" => Some(SOIL_GRASS_EDGE_B),
            "soil_shoulder_d" => Some(SOIL_SHOULDER_D),
            "asphalt" => Some(ASPHALT),
            "packed_snow" => Some(PACKED_SNOW),
            "ice" => Some(ICE),
            "snow_bank" => Some(SNOW_BANK),
            "snow_field" => Some(SNOW_FIELD),
            "snow_scrub" => Some(SNOW_SCRUB),
            "rock" => Some(ROCK),
            "grainy_snow" => Some(GRAINY_SNOW),
            "shallow_water" => Some(SHALLOW_WATER),
            "mud" => Some(MUD),
            "deep_water" => Some(DEEP_WATER),
            _ => None,
        }
    }

    /// Maps each semantic terrain surface to its acoustic material family.
    pub const fn acoustic_surface(self) -> AcousticSurface {
        match self {
            Self::Gravel => AcousticSurface::Gravel,
            Self::Grass | Self::Mud | Self::Soil | Self::SoilGrassEdge => {
                AcousticSurface::SoftEarth
            }
            Self::Asphalt => AcousticSurface::Asphalt,
            Self::PackedSnow
            | Self::GrainySnow
            | Self::SnowBank
            | Self::SnowField
            | Self::SnowScrub => AcousticSurface::Snow,
            Self::Ice | Self::ShallowWater | Self::DeepWater => AcousticSurface::IceWater,
            Self::Rock => AcousticSurface::Rock,
            Self::Road | Self::Default => AcousticSurface::Generic,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(super) enum AcousticSurface {
    Gravel,
    SoftEarth,
    Asphalt,
    Snow,
    IceWater,
    Rock,
    Generic,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct RoadCable {
    pub a: Vec2,
    pub b: Vec2,
    pub y: f32,
    pub half_width: f32,
    pub height: f32,
}

pub(super) struct Terrain {
    pub ground_colors: super::ground_color::GroundColors,
    vertices: Vec<Vec3>,
    faces: Vec<Face>,
    cells: HashMap<IVec2, Vec<usize>>,
    grid_min: IVec2,
    grid_max: IVec2,
    road_cables: Vec<RoadCable>,
}

struct Face {
    indices: [usize; 3],
    surface: u16,
    triangle: Option<Triangle>,
    first_cell: IVec2,
}

#[derive(Clone, Copy)]
pub(super) struct Ground {
    pub height: f32,
    pub normal: Vec3,
    pub surface: u16,
}

pub(super) struct PressureProjection {
    pub shares: SurfaceShares,
    pub moment: Vec2,
    pub supported: f32,
    pub full: bool,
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
            | GRAVEL_ROAD_A
            | GRAVEL_ROAD_B
            | GRASS_VERGE_B
            | SOIL_SHOULDER_A
            | GRASS_VERGE_C
            | SOIL_GRASS_EDGE_A
            | SOIL_SHOULDER_C
            | SOIL_SHOULDER_D
    )
}

fn cell(point: Vec2) -> IVec2 {
    (point / CELL_SIZE).floor().as_ivec2()
}

impl Terrain {
    pub fn acoustic_mesh(&self) -> (&[Vec3], impl Iterator<Item = ([usize; 3], u16)> + '_) {
        (
            &self.vertices,
            self.faces.iter().map(|face| (face.indices, face.surface)),
        )
    }

    pub fn new(mesh: CollisionMesh) -> Self {
        let vertices: Vec<_> = mesh
            .vertices
            .into_iter()
            .map(|[x, y, z]| vec3(x as f32, y as f32, z as f32))
            .collect();
        Self::from_geometry(vertices, mesh.surfaces)
    }

    pub fn from_geometry(
        vertices: Vec<Vec3>,
        surfaces: impl IntoIterator<Item = (u16, Vec<[usize; 3]>)>,
    ) -> Self {
        let mut faces = Vec::new();
        let mut cells: HashMap<IVec2, Vec<usize>> = HashMap::new();
        let mut grid_min = IVec2::splat(i32::MAX);
        let mut grid_max = IVec2::splat(i32::MIN);
        for (surface, triangles) in surfaces {
            for indices in triangles {
                let [a, b, c] = indices.map(|index| vertices[index].xz());
                let min = cell(a.min(b).min(c));
                let max = cell(a.max(b).max(c));
                grid_min = grid_min.min(min);
                grid_max = grid_max.max(max);
                for x in min.x..=max.x {
                    for z in min.y..=max.y {
                        cells.entry(ivec2(x, z)).or_default().push(faces.len());
                    }
                }
                faces.push(Face {
                    indices,
                    surface,
                    triangle: Triangle::new(indices.map(|index| vertices[index])),
                    first_cell: min,
                });
            }
        }
        if faces.is_empty() {
            grid_min = IVec2::ZERO;
            grid_max = IVec2::ZERO;
        }
        Self {
            ground_colors: Default::default(),
            vertices,
            faces,
            cells,
            grid_min,
            grid_max,
            road_cables: Vec::new(),
        }
    }

    pub fn set_road_cables(&mut self, cables: Vec<RoadCable>) {
        self.road_cables = cables;
    }

    pub fn init_ground_colors(
        &mut self,
        materials: &[super::stage_model::GroundMaterial],
    ) -> Result<()> {
        let mut colors = super::ground_color::GroundColors::new(materials)?;
        colors.calibrate_surface_references(|pt| {
            self.ground(pt.xz(), pt.y)
                .map(|g| SurfaceKind::from_id(g.surface))
        });
        self.ground_colors = colors;
        Ok(())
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
        tires: super::Tires,
    ) -> super::surface_detail::SurfaceDetail {
        self.ground_colors.sample_surface_detail(
            patch_center,
            along,
            across,
            world_velocity,
            surface_kind,
            wetness,
            tires,
        )
    }

    pub fn add_face(&mut self, vertices: [Vec3; 3], surface: u16) {
        let start = self.vertices.len();
        self.vertices.extend(vertices);
        let indices = [start, start + 1, start + 2];
        let [a, b, c] = vertices.map(|v| v.xz());
        let min = cell(a.min(b).min(c));
        let max = cell(a.max(b).max(c));
        if self.faces.is_empty() {
            self.grid_min = min;
            self.grid_max = max;
        } else {
            self.grid_min = self.grid_min.min(min);
            self.grid_max = self.grid_max.max(max);
        }
        let face_index = self.faces.len();
        for x in min.x..=max.x {
            for z in min.y..=max.y {
                self.cells.entry(ivec2(x, z)).or_default().push(face_index);
            }
        }
        self.faces.push(Face {
            indices,
            surface,
            triangle: Triangle::new(vertices),
            first_cell: min,
        });
    }

    #[cfg(test)]
    pub fn road_cables(&self) -> &[RoadCable] {
        &self.road_cables
    }

    /// Returns sorted, deduplicated HPC surface IDs that map to `SurfaceKind::Default`.
    pub fn unknown_surface_ids(&self) -> Vec<u16> {
        let mut unknown: Vec<u16> = self
            .faces
            .iter()
            .map(|face| face.surface)
            .filter(|&id| SurfaceKind::from_id(id) == SurfaceKind::Default)
            .collect();
        unknown.sort_unstable();
        unknown.dedup();
        unknown
    }

    /// The continuous slice of ground containing the route point, in metres to either side.
    pub fn corridor_span(&self, point: Vec2, forward: Vec2) -> Option<RangeInclusive<f32>> {
        // Weld small gaps at mesh seams and include the edges despite rounding.
        const SEAM: f32 = 0.01;
        const CELL_PAD: f32 = 1e-4;
        if self.faces.is_empty() || forward.length_squared() < 1e-12 {
            return None;
        }
        let side = forward.perp();
        let mut visited = HashSet::new();
        let mut spans = Vec::new();
        let mut visit_cell = |key: IVec2| {
            let Some(indices) = self.cells.get(&key) else {
                return;
            };
            for &face_index in indices {
                if !visited.insert(face_index) {
                    continue;
                }
                let face = &self.faces[face_index];
                let [a, b, c] = face.indices.map(|index| {
                    let offset = self.vertices[index].xz() - point;
                    vec2(offset.dot(forward), offset.dot(side))
                });
                if a.x.min(b.x).min(c.x) > 0.0
                    || a.x.max(b.x).max(c.x) < 0.0
                    || (b - a).perp_dot(c - a).abs() < 0.001
                {
                    continue;
                }
                let (mut min, mut max) = (f32::INFINITY, f32::NEG_INFINITY);
                for (a, b) in [(a, b), (b, c), (c, a)] {
                    if a.x == 0.0 {
                        min = min.min(a.y);
                        max = max.max(a.y);
                    }
                    if (a.x < 0.0 && b.x > 0.0) || (a.x > 0.0 && b.x < 0.0) {
                        let crossing = a.y + (b.y - a.y) * (a.x / (a.x - b.x));
                        min = min.min(crossing);
                        max = max.max(crossing);
                    }
                }
                if min < max {
                    spans.push((min, max));
                }
            }
        };

        if side.x.abs() >= side.y.abs() {
            let slope = side.y / side.x;
            for cx in self.grid_min.x..=self.grid_max.x {
                let x0 = cx as f32 * CELL_SIZE - CELL_PAD;
                let x1 = (cx + 1) as f32 * CELL_SIZE + CELL_PAD;
                let z0 = point.y + (x0 - point.x) * slope;
                let z1 = point.y + (x1 - point.x) * slope;
                let cz_lo = (((z0.min(z1) - CELL_PAD) / CELL_SIZE).floor() as i32)
                    .max(self.grid_min.y);
                let cz_hi = (((z0.max(z1) + CELL_PAD) / CELL_SIZE).floor() as i32)
                    .min(self.grid_max.y);
                for cz in cz_lo..=cz_hi {
                    visit_cell(ivec2(cx, cz));
                }
            }
        } else {
            let slope = side.x / side.y;
            for cz in self.grid_min.y..=self.grid_max.y {
                let z0 = cz as f32 * CELL_SIZE - CELL_PAD;
                let z1 = (cz + 1) as f32 * CELL_SIZE + CELL_PAD;
                let x0 = point.x + (z0 - point.y) * slope;
                let x1 = point.x + (z1 - point.y) * slope;
                let cx_lo = (((x0.min(x1) - CELL_PAD) / CELL_SIZE).floor() as i32)
                    .max(self.grid_min.x);
                let cx_hi = (((x0.max(x1) + CELL_PAD) / CELL_SIZE).floor() as i32)
                    .min(self.grid_max.x);
                for cx in cx_lo..=cx_hi {
                    visit_cell(ivec2(cx, cz));
                }
            }
        }
        spans.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut spans = spans.into_iter();
        let (mut left, mut right) = spans.next()?;
        for (min, max) in spans {
            if min <= right + SEAM {
                right = right.max(max);
                continue;
            }
            if left <= SEAM && right >= -SEAM {
                return Some(left - SEAM..=right + SEAM);
            }
            (left, right) = (min, max);
        }
        (left <= SEAM && right >= -SEAM).then_some(left - SEAM..=right + SEAM)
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
        let Some(mut ground) = nearest else {
            return None;
        };
        if !self.road_cables.is_empty() {
            let mut best: Option<(f32, Vec2, f32)> = None;
            for cable in &self.road_cables {
                if cable.y < ground.height - 0.02 || (ground.height - cable.y).abs() > 0.5 {
                    continue;
                }
                let ab = cable.b - cable.a;
                let ab_len_sq = ab.length_squared();
                let t = if ab_len_sq > 1e-8 {
                    ((point - cable.a).dot(ab) / ab_len_sq).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let delta = point - (cable.a + ab * t);
                let dist = delta.length();
                if dist < cable.half_width {
                    let phase = std::f32::consts::PI * dist / cable.half_width;
                    let dh = 0.5 * cable.height * (1.0 + phase.cos());
                    if best.is_none_or(|(prev_dh, _, _)| dh > prev_dh) {
                        let slope = -0.5
                            * cable.height
                            * (std::f32::consts::PI / cable.half_width)
                            * phase.sin();
                        let dir = if dist > 1e-5 {
                            delta / dist
                        } else {
                            Vec2::ZERO
                        };
                        best = Some((dh, dir, slope));
                    }
                }
            }
            if let Some((dh, dir, slope)) = best {
                ground.height += dh;
                ground.normal =
                    (ground.normal + vec3(-dir.x * slope, 0.0, -dir.y * slope)).normalize();
            }
        }
        Some(ground)
    }

    /// All distinct terrain heights covering `point` in XZ, sorted from lowest to highest.
    pub fn heights_at(&self, point: Vec2) -> Vec<(f32, u16)> {
        let Some(indices) = self.cells.get(&cell(point)) else {
            return Vec::new();
        };
        let mut hits = Vec::new();
        for &index in indices {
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
            hits.push((height, face.surface));
        }
        hits.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut distinct: Vec<(f32, u16)> = Vec::with_capacity(hits.len());
        for (height, surface) in hits {
            if distinct
                .last()
                .is_none_or(|&(prev, _)| (height - prev).abs() > 0.005)
            {
                distinct.push((height, surface));
            }
        }
        distinct
    }

    pub fn pressure_projection(
        &self,
        center: Vec3,
        along: Vec3,
        across: Vec3,
        normal: Vec3,
        shape: &PressureShape,
        hub_surface: u16,
    ) -> Option<PressureProjection> {
        let (mut shares, overlap) =
            self.integrate_footprint(center, along, across, normal, shape)?;
        // Overlapping faces may count the same region twice. Cap their
        // effective coverage at the area of the footprint.
        let area_scale = (shape.area / overlap.area).min(1.0);
        let total = (shape.weight / area_scale).max(overlap.weight);
        let missing = total - overlap.weight;
        if missing > 0.0 && !shares.add(hub_surface, missing) {
            return None;
        }
        shares.normalize();
        Some(PressureProjection {
            shares,
            moment: overlap.moment / total,
            supported: overlap.weight / total,
            full: (0.99..=1.01).contains(&(overlap.area / shape.area)),
        })
    }

    fn integrate_footprint(
        &self,
        center: Vec3,
        along: Vec3,
        across: Vec3,
        normal: Vec3,
        shape: &PressureShape,
    ) -> Option<(SurfaceShares, PressureIntegral)> {
        let extent = along.xz().abs() + across.xz().abs();
        let min = cell(center.xz() - extent);
        let max = cell(center.xz() + extent);
        let local_x = along / along.length_squared();
        let local_y = across / across.length_squared();
        let mut shares = SurfaceShares::default();
        let mut total = PressureIntegral::default();
        for x in min.x..=max.x {
            for z in min.y..=max.y {
                let key = ivec2(x, z);
                let Some(indices) = self.cells.get(&key) else {
                    continue;
                };
                for &index in indices {
                    let face = &self.faces[index];
                    if key != face.first_cell.max(min) {
                        continue;
                    }
                    let world = face.indices.map(|i| self.vertices[i] - center);
                    let projected =
                        world.map(|v| vec3(v.dot(local_x), v.dot(local_y), v.dot(normal)));
                    let facet = footprint_overlap(projected, shape);
                    if facet.area > 1e-6 {
                        total.area += facet.area;
                        if facet.weight > 0.0 && !shares.add(face.surface, facet.weight) {
                            return None;
                        }
                        total.weight += facet.weight.max(0.0);
                        total.moment += facet.moment;
                    }
                }
            }
        }
        (total.weight > 0.0).then_some((shares, total))
    }
}

// Clip the road face to the footprint outline, then integrate its pressure.
fn footprint_overlap(triangle: [Vec3; 3], shape: &PressureShape) -> PressureIntegral {
    let mut polygon = [Vec3::ZERO; MAX_VERTICES];
    polygon[..3].copy_from_slice(&triangle);
    let mut count = 3;
    for (a, b) in shape
        .edge
        .iter()
        .copied()
        .zip(shape.edge.iter().copied().cycle().skip(1))
    {
        let edge = b - a;
        (polygon, count) = clip_patch(&polygon[..count], |p| edge.perp_dot(p.truncate() - a));
        if count < 3 {
            return PressureIntegral::default();
        }
    }
    for sign in [-1.0, 1.0] {
        // Keep the portion of a sloping face that lies near the contact plane.
        (polygon, count) = clip_patch(&polygon[..count], |p| PATCH_PLANE_TOLERANCE_M - sign * p.z);
        if count < 3 {
            return PressureIntegral::default();
        }
    }
    let points = &polygon[..count];
    if points.iter().all(|point| point.z.abs() < 1e-6) {
        return shape.integrate(&polygon.map(Vec3::truncate)[..count]);
    }
    let mut integral = PressureIntegral::default();
    // Fade confidence in the plane projection with the height residual.
    // The remaining load uses the point contact; it is not discarded.
    for sign in [-1.0, 1.0] {
        let (side, count) = clip_patch(points, |p| sign * p.z);
        if count >= 3 {
            let part = shape.integrate_height(&side[..count], sign / PATCH_PLANE_TOLERANCE_M);
            integral.area += part.area;
            integral.weight += part.weight;
            integral.moment += part.moment;
        }
    }
    integral
}

const MAX_VERTICES: usize = 10 + OUTLINE_POINTS;

fn clip_patch(polygon: &[Vec3], distance: impl Fn(Vec3) -> f32) -> ([Vec3; MAX_VERTICES], usize) {
    let mut result = [Vec3::ZERO; MAX_VERTICES];
    if polygon.is_empty() {
        return (result, 0);
    }
    let mut count = 0;
    let mut a = polygon[polygon.len() - 1];
    let mut da = distance(a);
    for &b in polygon {
        let db = distance(b);
        if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
            if count < MAX_VERTICES {
                result[count] = a.lerp(b, da / (da - db));
                count += 1;
            }
        }
        if db >= 0.0 && count < MAX_VERTICES {
            result[count] = b;
            count += 1;
        }
        a = b;
        da = db;
    }
    (result, count)
}

#[cfg(test)]
#[test]
fn footprint_load_crosses_a_material_edge_continuously_across_grid_cells() {
    let left = [
        vec3(-2.0, 0.0, -2.0),
        vec3(0.0, 0.0, -2.0),
        vec3(-2.0, 0.0, 2.0),
        vec3(0.0, 0.0, 2.0),
    ];
    let right = [
        vec3(0.0, 0.0, -2.0),
        vec3(2.0, 0.0, -2.0),
        vec3(0.0, 0.0, 2.0),
        vec3(2.0, 0.0, 2.0),
    ];
    let terrain = |id, rise| {
        Terrain::from_geometry(
            left.into_iter()
                .chain(right.map(|p| p + Vec3::Y * rise))
                .collect(),
            [
                (ASPHALT, vec![[0, 1, 2], [2, 1, 3]]),
                (id, vec![[4, 5, 7], [4, 7, 6]]),
            ],
        )
    };
    let (patch, shape) = super::footprint::Footprint::distributed(
        super::footprint::Profile::for_tires(super::Tires::DryTarmac),
        0.33,
        0.012,
        0.06,
        3500.0,
    )
    .unwrap();
    let distributed = |terrain: &Terrain, x| {
        terrain
            .pressure_projection(
                vec3(x + patch.lateral_offset_m, 0.0, 0.0),
                Vec3::Z * (0.5 * patch.length_m),
                Vec3::X * (0.5 * patch.width_m),
                Vec3::Y,
                &shape,
                ASPHALT,
            )
            .unwrap()
    };
    let mixed = terrain(GRASS_VERGE_A, 0.0);
    let mut previous = 0.0;
    for i in -8..=8 {
        let weight = distributed(&mixed, i as f32 * 0.01);
        let grass = weight
            .shares
            .as_slice()
            .iter()
            .find(|p| p.0 == GRASS_VERGE_A)
            .unwrap()
            .1;
        assert!(grass > previous);
        previous = grass;
        assert!((weight.shares.as_slice().iter().map(|p| p.1).sum::<f32>() - 1.0).abs() < 1e-6);
    }
    assert_eq!(
        distributed(&terrain(ASPHALT, 0.0), 0.0).shares.as_slice(),
        &[(ASPHALT, 1.0)]
    );
    let step = terrain(GRASS_VERGE_A, 0.05);
    let partial = distributed(&step, 0.0);
    assert!(!partial.full);
    assert!((0.1..0.9).contains(&partial.supported));
    assert_eq!(partial.shares.as_slice(), &[(ASPHALT, 1.0)]);
    let before = distributed(&step, -0.001);
    let after = distributed(&step, 0.001);
    assert!(before.supported > partial.supported && partial.supported > after.supported);
    assert!((before.moment.y - after.moment.y).abs() < 0.05);

    let sloped = Terrain::from_geometry(
        left.into_iter()
            .chain(right.map(|v| v.with_y(v.x * 0.25)))
            .collect(),
        [
            (ASPHALT, vec![[0, 1, 2], [2, 1, 3]]),
            (GRASS_VERGE_A, vec![[4, 5, 7], [4, 7, 6]]),
        ],
    );
    let along_slope = distributed(&sloped, 0.0);
    assert!(!along_slope.full && along_slope.supported > partial.supported);
    assert!(
        along_slope
            .shares
            .as_slice()
            .iter()
            .any(|&(id, weight)| id == GRASS_VERGE_A && weight > 0.1)
    );
    let shoulder_share = |height| {
        distributed(&terrain(GRASS_VERGE_A, height), 0.0)
            .shares
            .as_slice()
            .iter()
            .find(|&&(id, _)| id == GRASS_VERGE_A)
            .map_or(0.0, |&(_, share)| share)
    };
    let flat_share = shoulder_share(0.0);
    assert!((shoulder_share(0.006) - 0.5 * flat_share).abs() < 1e-5);
    assert!(shoulder_share(0.0119) > 0.0 && shoulder_share(0.0119) < 0.01);
    assert_eq!(shoulder_share(0.0121), 0.0);
}

pub(super) fn start_pose(start: &[u8]) -> Result<(Vec3, f32)> {
    if start.len() != 48 {
        return Err("Bloc de départ BSP inattendu".into());
    }
    let fixed = |offset| -> Result<f32> {
        Ok(i32::from_le_bytes(crate::field(start, offset)?) as f32 / 65536.0)
    };
    // The PC BSP contains a basis (sometimes uniformly scaled, e.g. 1.3x in aus01.bsp)
    // followed by the world-space start position.
    let forward = track_to_world(vec3(fixed(24)?, 0.0, fixed(32)?));
    if !forward.is_finite() || forward.length_squared() < 1e-4 {
        return Err("Direction de départ BSP invalide".into());
    }
    Ok((
        track_to_world(vec3(fixed(36)?, fixed(40)?, fixed(44)?)),
        forward.x.atan2(forward.z),
    ))
}

#[test]
fn start_pose_accepts_uniformly_scaled_bsp_and_rejects_zero_direction() {
    let make_bsp = |fx: f32, fz: f32, pos: [f32; 3]| -> [u8; 48] {
        let mut buf = [0u8; 48];
        let write = |buf: &mut [u8; 48], offset: usize, value: f32| {
            let fixed = (value * 65536.0).round() as i32;
            buf[offset..offset + 4].copy_from_slice(&fixed.to_le_bytes());
        };
        write(&mut buf, 24, fx);
        write(&mut buf, 32, fz);
        write(&mut buf, 36, pos[0]);
        write(&mut buf, 40, pos[1]);
        write(&mut buf, 44, pos[2]);
        buf
    };
    let unit = start_pose(&make_bsp(0.5547, 0.8321, [169.75, 7.15, 534.35])).unwrap();
    let scaled = start_pose(&make_bsp(0.7211, 1.0817, [169.75, 7.15, 534.35])).unwrap();
    assert_eq!(unit.0, scaled.0);
    assert!((unit.1 - scaled.1).abs() < 1e-3);
    assert!(start_pose(&make_bsp(0.0, 0.0, [0.0, 0.0, 0.0])).is_err());
}

#[test]
fn road_cable_adds_smooth_bump_and_ignores_buried_cables() {
    let mut terrain = Terrain::from_geometry(
        vec![
            vec3(-5.0, 0.0, -5.0),
            vec3(5.0, 0.0, -5.0),
            vec3(-5.0, 0.0, 5.0),
            vec3(5.0, 0.0, 5.0),
        ],
        [(ASPHALT, vec![[0, 1, 2], [1, 3, 2]])],
    );
    terrain.set_road_cables(vec![
        RoadCable {
            a: vec2(-3.0, 0.0),
            b: vec2(3.0, 0.0),
            y: 0.05,
            half_width: 0.075,
            height: 0.014,
        },
        RoadCable {
            a: vec2(-3.0, 2.0),
            b: vec2(3.0, 2.0),
            y: -0.04,
            half_width: 0.075,
            height: 0.014,
        },
    ]);
    let crest = terrain.ground(vec2(0.0, 0.0), 0.0).unwrap();
    assert!((crest.height - 0.014).abs() < 1e-5);
    assert!((crest.normal - Vec3::Y).length() < 1e-4);
    let front = terrain.ground(vec2(0.0, -0.0375), 0.0).unwrap();
    let back = terrain.ground(vec2(0.0, 0.0375), 0.0).unwrap();
    assert!((front.height - 0.007).abs() < 1e-4);
    assert!((back.height - 0.007).abs() < 1e-4);
    assert!(front.normal.z < -0.05 && back.normal.z > 0.05);
    assert!((front.normal.z + back.normal.z).abs() < 1e-4);
    let outside = terrain.ground(vec2(0.0, 0.08), 0.0).unwrap();
    assert!(outside.height.abs() < 1e-5);
    let buried = terrain.ground(vec2(0.0, 2.0), 0.0).unwrap();
    assert!(buried.height.abs() < 1e-5);
}

#[cfg(test)]
#[test]
fn clip_patch_guards_empty_and_max_vertices() {
    let (_, empty_count) = clip_patch(&[], |_| 1.0);
    assert_eq!(empty_count, 0);

    let oversized: Vec<Vec3> = (0..(MAX_VERTICES + 12))
        .map(|i| vec3(i as f32, if i % 2 == 0 { 1.0 } else { -1.0 }, 0.0))
        .collect();
    let (_, clamped_count) = clip_patch(&oversized, |p| p.y);
    assert_eq!(clamped_count, MAX_VERTICES);
}

#[cfg(test)]
#[test]
fn corridor_span_matches_full_scan_across_cells_and_diagonals() {
    // Strip spanning multiple 16 m cells in X (-40..=40) and Z (-20..=20), plus a disjoint island.
    let terrain = Terrain::from_geometry(
        vec![
            vec3(-40.0, 0.0, -20.0),
            vec3(40.0, 0.0, -20.0),
            vec3(-40.0, 0.0, 20.0),
            vec3(40.0, 0.0, 20.0),
            vec3(60.0, 0.0, -20.0),
            vec3(80.0, 0.0, -20.0),
            vec3(60.0, 0.0, 20.0),
            vec3(80.0, 0.0, 20.0),
        ],
        [(ASPHALT, vec![[0, 1, 2], [1, 3, 2], [4, 5, 6], [5, 7, 6]])],
    );
    // Orthogonal cut along X (forward = +Z, side = (-1, 0)).
    let ortho = terrain.corridor_span(vec2(0.0, 0.0), Vec2::Y).unwrap();
    assert!((*ortho.start() - (-40.01)).abs() < 1e-3);
    assert!((*ortho.end() - 40.01).abs() < 1e-3);

    // Cut right on a cell boundary (z = 16.0).
    let seam = terrain.corridor_span(vec2(0.0, 16.0), Vec2::Y).unwrap();
    assert!((*seam.start() - (-40.01)).abs() < 1e-3);
    assert!((*seam.end() - 40.01).abs() < 1e-3);

    // Diagonal cut (45 deg): side = (-1, 1)/sqrt(2), hits z = ±20 at t = ±20*sqrt(2).
    let diag = terrain
        .corridor_span(vec2(0.0, 0.0), vec2(1.0, 1.0).normalize())
        .unwrap();
    let expected = 20.0 * std::f32::consts::SQRT_2;
    assert!((*diag.start() - (-expected - 0.01)).abs() < 0.05);
    assert!((*diag.end() - (expected + 0.01)).abs() < 0.05);
}

#[cfg(test)]
#[test]
fn surface_kind_maps_all_known_hpc_ids() {
    assert_eq!(SurfaceKind::from_id(ASPHALT), SurfaceKind::Asphalt);
    assert_eq!(SurfaceKind::from_id(GRAVEL_ROAD_A), SurfaceKind::Gravel);
    assert_eq!(SurfaceKind::from_id(GRAVEL_ROAD_B), SurfaceKind::Gravel);
    assert_eq!(SurfaceKind::from_id(GRASS_VERGE_A), SurfaceKind::Grass);
    assert_eq!(SurfaceKind::from_id(SOIL_SHOULDER_A), SurfaceKind::Soil);
    assert_eq!(
        SurfaceKind::from_id(SOIL_GRASS_EDGE_A),
        SurfaceKind::SoilGrassEdge
    );
    assert_eq!(SurfaceKind::from_id(PACKED_SNOW), SurfaceKind::PackedSnow);
    assert_eq!(SurfaceKind::from_id(GRAINY_SNOW), SurfaceKind::GrainySnow);
    assert_eq!(SurfaceKind::from_id(ICE), SurfaceKind::Ice);
    assert_eq!(SurfaceKind::from_id(SNOW_BANK), SurfaceKind::SnowBank);
    assert_eq!(SurfaceKind::from_id(SNOW_FIELD), SurfaceKind::SnowField);
    assert_eq!(SurfaceKind::from_id(SNOW_SCRUB), SurfaceKind::SnowScrub);
    assert_eq!(SurfaceKind::from_id(ROCK), SurfaceKind::Rock);
    assert_eq!(SurfaceKind::from_id(MUD), SurfaceKind::Mud);
    assert_eq!(
        SurfaceKind::from_id(SHALLOW_WATER),
        SurfaceKind::ShallowWater
    );
    assert_eq!(SurfaceKind::from_id(DEEP_WATER), SurfaceKind::DeepWater);
    assert_eq!(SurfaceKind::from_id(999), SurfaceKind::Default);
}
