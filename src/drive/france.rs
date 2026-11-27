use std::collections::{BTreeMap, HashMap};

use image_dds::ddsfile::{AlphaMode, D3D10ResourceDimension, Dds, DxgiFormat, NewDxgiParams};
use macroquad::prelude::*;

use super::{
    DriveData,
    map_sdk::{Kind, Layer, Manifest, Node, vertex},
    obstacles::Obstacles,
    route::Route,
    stage_model::{
        GroundMaterial, SCENERY_CELL_SIZE, SceneryMaterial, SceneryVertex, StageModel, StageVertex,
    },
    terrain::{ASPHALT, Terrain},
};
use crate::Result;

pub(super) const NAME: &str = "Col des Genêts";
const ROAD_HALF: f32 = 2.85;
const SHOULDER: f32 = 3.65;
const TILE: f32 = 8.0;
const SEARCH_CELL: f32 = 32.0;
const RUNOUT: f32 = 65.0;
const APPROACH: f32 = 55.0;

// Distances are in metres. A positive change in heading turns toward world +X (left).
// The entry and exit of each bend ease into the constant-radius section.
const SECTIONS: &[(f32, f32, u8)] = &[
    (156.0, 0.0, 0),
    (86.0, 38.0, 2),
    (96.0, 0.0, 0),
    (96.0, -78.0, 4),
    (113.0, 0.0, 0),
    (85.0, 49.0, 3),
    (130.0, 0.0, 0),
    (84.0, 157.0, 8),
    (151.0, 0.0, 0),
    (98.0, -156.0, 8),
    (195.0, 0.0, 0),
    (90.0, -44.0, 3),
    (132.0, 0.0, 0),
    (69.0, 77.0, 5),
    (115.0, 0.0, 0),
    (62.0, -71.0, 5),
    (188.0, 0.0, 0),
    (94.0, 72.0, 4),
    (142.0, 0.0, 0),
    (100.0, -81.0, 4),
    (182.0, 0.0, 0),
    (104.0, 58.0, 3),
    (128.0, 0.0, 0),
];

#[derive(Clone, Copy)]
struct Station {
    distance: f32,
    point: Vec2,
    heading: f32,
}

impl Station {
    fn forward(self) -> Vec2 {
        vec2(self.heading.sin(), self.heading.cos())
    }

    fn lateral(self) -> Vec2 {
        self.forward().perp()
    }
}

struct Road {
    stations: Vec<Station>,
    cells: HashMap<IVec2, Vec<usize>>,
    gates: Vec<(Vec2, bool, Option<u32>)>,
    length: f32,
}

impl Road {
    fn new() -> Self {
        let mut station = Station {
            distance: -APPROACH,
            point: vec2(0.0, -APPROACH),
            heading: 0.0,
        };
        let mut stations = vec![station];
        let mut calls = Vec::new();
        let length: f32 = SECTIONS.iter().map(|section| section.0).sum();
        for (span, degrees, turn) in std::iter::once((APPROACH, 0.0, 0))
            .chain(SECTIONS.iter().copied())
            .chain(std::iter::once((RUNOUT, 0.0, 0)))
        {
            let origin = station;
            let angle = degrees.to_radians();
            let steps = (span / 2.0).ceil() as usize;
            let step = span / steps as f32;
            if turn != 0 {
                let direction = if degrees > 0.0 { 1 } else { 2 };
                calls.push((
                    origin.distance,
                    false,
                    Some(u32::from(turn) | direction << 4),
                ));
            }
            for index in 1..=steps {
                let fraction = index as f32 / steps as f32;
                let heading = origin.heading + angle * eased_turn(fraction);
                let middle = (station.heading + heading) * 0.5;
                station = Station {
                    distance: origin.distance + fraction * span,
                    point: station.point + vec2(middle.sin(), middle.cos()) * step,
                    heading,
                };
                stations.push(station);
            }
        }
        let mut road = Self {
            stations,
            cells: HashMap::new(),
            gates: Vec::new(),
            length,
        };
        let sectors = [length * 0.33, length * 0.67, length];
        let mut gates: Vec<_> = sectors.into_iter().map(|at| (at, true, None)).collect();
        gates.extend(calls);
        let regular: Vec<_> = (0..length as usize)
            .step_by(12)
            .map(|at| at as f32)
            .filter(|at| {
                gates
                    .iter()
                    .all(|&(special, _, _)| (special - at).abs() > 2.0)
            })
            .map(|at| (at, false, None))
            .collect();
        gates.extend(regular);
        gates.sort_by(|a, b| a.0.total_cmp(&b.0));
        road.gates = gates
            .into_iter()
            .map(|(at, split, call)| (road.station(at).point, split, call))
            .collect();
        for (index, pair) in road.stations.windows(2).enumerate() {
            let a = pair[0].point;
            let b = pair[1].point;
            let min = ((a.min(b) - Vec2::splat(64.0)) / SEARCH_CELL)
                .floor()
                .as_ivec2();
            let max = ((a.max(b) + Vec2::splat(64.0)) / SEARCH_CELL)
                .floor()
                .as_ivec2();
            for x in min.x..=max.x {
                for z in min.y..=max.y {
                    road.cells.entry(ivec2(x, z)).or_default().push(index);
                }
            }
        }
        road
    }

    fn nearest(&self, point: Vec2) -> Option<(f32, f32)> {
        nearest_station(&self.stations, &self.cells, point)
    }

    fn station(&self, distance: f32) -> Station {
        let index = self
            .stations
            .partition_point(|station| station.distance < distance);
        let b = self.stations[index.clamp(1, self.stations.len() - 1)];
        let a = self.stations[index.clamp(1, self.stations.len() - 1) - 1];
        let fraction = ((distance - a.distance) / (b.distance - a.distance)).clamp(0.0, 1.0);
        Station {
            distance,
            point: a.point.lerp(b.point, fraction),
            heading: a.heading + (b.heading - a.heading) * fraction,
        }
    }
}

fn nearest_station(
    stations: &[Station],
    cells: &HashMap<IVec2, Vec<usize>>,
    point: Vec2,
) -> Option<(f32, f32)> {
    let cell = (point / SEARCH_CELL).floor().as_ivec2();
    cells
        .get(&cell)?
        .iter()
        .map(|&index| {
            let a = stations[index];
            let b = stations[index + 1];
            let edge = b.point - a.point;
            let ratio = ((point - a.point).dot(edge) / edge.length_squared()).clamp(0.0, 1.0);
            let distance = point.distance_squared(a.point + edge * ratio);
            (a.distance + (b.distance - a.distance) * ratio, distance)
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(station, squared)| (station, squared.sqrt()))
}

fn eased_turn(fraction: f32) -> f32 {
    const RAMP: f32 = 0.18;
    let integrated = if fraction < RAMP {
        fraction * fraction / (2.0 * RAMP)
    } else if fraction <= 1.0 - RAMP {
        fraction - RAMP * 0.5
    } else {
        let remaining = 1.0 - fraction;
        1.0 - RAMP - remaining * remaining / (2.0 * RAMP)
    };
    integrated / (1.0 - RAMP)
}

fn smooth(value: f32) -> f32 {
    let t = value.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[derive(Clone, Copy)]
struct Sample {
    point: Vec3,
    offset: f32,
}

fn sample(road: &Road, point: Vec2) -> Sample {
    let broad = 14.0
        + point.y * 0.041
        + point.x * 0.025
        + 12.0 * (point.x * 0.007 + point.y * 0.004).sin()
        + 6.0 * (point.x * 0.019 - point.y * 0.009).sin();
    let (station, offset) = road.nearest(point).unwrap_or((0.0, 100.0));
    let bend = road.station(station).point;
    let base = 14.0
        + bend.y * 0.041
        + bend.x * 0.025
        + 4.2 * (station * 0.007).sin()
        + 1.7 * (station * 0.020).sin();
    let crown = offset.min(ROAD_HALF) * 0.018;
    let verge = (offset - SHOULDER).max(0.0);
    let embankment = (verge * 0.28).min(8.0)
        * (bend.x * 0.018 + bend.y * 0.012 + (point.x - bend.x) * 0.039).sin();
    let roughness = smooth(verge / 6.0) * (point.x * 0.29 + point.y * 0.17).sin() * 0.39;
    let height = (base - crown + embankment + roughness).lerp(broad, smooth((offset - 9.0) / 48.0));
    Sample {
        point: vec3(point.x, height, point.y),
        offset,
    }
}

fn clip(input: &[Sample], limit: f32, inside: bool) -> Vec<Sample> {
    let accepted = |vertex: Sample| (vertex.offset <= limit) == inside;
    let mut polygon = Vec::with_capacity(4);
    if let Some(&last) = input.last() {
        let mut previous = last;
        for &current in input {
            if accepted(previous) != accepted(current) {
                let ratio = (limit - previous.offset) / (current.offset - previous.offset);
                polygon.push(Sample {
                    point: previous.point.lerp(current.point, ratio),
                    offset: limit,
                });
            }
            if accepted(current) {
                polygon.push(current);
            }
            previous = current;
        }
    }
    polygon
}

const SURFACES: [u16; 3] = [ASPHALT, 26, 21];

#[derive(Default)]
struct Landscape {
    mesh: [Vec<StageVertex>; 3],
    vertices: Vec<Vec3>,
    faces: [Vec<[usize; 3]>; 3],
}

impl Landscape {
    fn polygon(&mut self, layer: usize, polygon: &[Sample]) {
        for index in 1..polygon.len().saturating_sub(1) {
            let points = [
                polygon[0].point,
                polygon[index].point,
                polygon[index + 1].point,
            ];
            let normal = (points[1] - points[0]).cross(points[2] - points[0]);
            if normal.length_squared() < 0.000001 {
                continue;
            }
            let normal = normal.normalize();
            let start = self.vertices.len();
            self.vertices.extend(points);
            self.faces[layer].push([start, start + 1, start + 2]);
            self.mesh[layer].extend(points.map(|position| StageVertex {
                position,
                normal,
                uv: position.xz() / [4.2, 5.0, 12.0][layer],
            }));
        }
    }

    fn triangle(&mut self, triangle: [Sample; 3]) {
        if triangle.iter().all(|v| v.offset > SHOULDER) {
            self.polygon(2, &triangle);
            return;
        }
        let off_road = clip(&triangle, ROAD_HALF, false);
        self.polygon(0, &clip(&triangle, ROAD_HALF, true));
        self.polygon(1, &clip(&off_road, SHOULDER, true));
        self.polygon(2, &clip(&off_road, SHOULDER, false));
    }
}

fn landscape(road: &Road) -> Landscape {
    let (min, max) = road.stations.iter().fold(
        (Vec2::splat(f32::INFINITY), Vec2::splat(f32::NEG_INFINITY)),
        |(min, max), station| (min.min(station.point), max.max(station.point)),
    );
    let min = ((min - Vec2::splat(150.0)) / TILE).floor().as_ivec2();
    let max = ((max + Vec2::splat(150.0)) / TILE).ceil().as_ivec2();
    let detailed = |cell: IVec2| {
        road.nearest((cell.as_vec2() + Vec2::splat(0.5)) * TILE)
            .is_some_and(|(_, offset)| offset < 14.0)
    };
    let mut terrain = Landscape::default();
    for x in min.x..max.x {
        for z in min.y..max.y {
            let cell = ivec2(x, z);
            let origin = cell.as_vec2() * TILE;
            if detailed(cell) {
                let samples: [[Sample; 5]; 5] = std::array::from_fn(|x| {
                    std::array::from_fn(|z| {
                        sample(road, origin + vec2(x as f32, z as f32) * (TILE / 4.0))
                    })
                });
                for x in 0..4 {
                    for z in 0..4 {
                        let [a, b, c, d] = [
                            samples[x][z],
                            samples[x][z + 1],
                            samples[x + 1][z + 1],
                            samples[x + 1][z],
                        ];
                        terrain.triangle([a, b, c]);
                        terrain.triangle([a, c, d]);
                    }
                }
            } else {
                let center = sample(road, origin + Vec2::splat(TILE / 2.0));
                let corners = [Vec2::ZERO, Vec2::Y, Vec2::ONE, Vec2::X];
                let adjacent = [IVec2::NEG_X, IVec2::Y, IVec2::X, IVec2::NEG_Y];
                for side in 0..4 {
                    let a = corners[side];
                    let b = corners[(side + 1) % 4];
                    // Match every subdivided vertex on neighbouring detailed tiles.
                    let count = if detailed(cell + adjacent[side]) {
                        4
                    } else {
                        1
                    };
                    let mut previous = sample(road, origin + a * TILE);
                    for index in 1..=count {
                        let next =
                            sample(road, origin + a.lerp(b, index as f32 / count as f32) * TILE);
                        terrain.triangle([center, previous, next]);
                        previous = next;
                    }
                }
            }
        }
    }
    terrain
}

fn hash(seed: u32) -> u32 {
    let seed = (seed ^ (seed >> 16)).wrapping_mul(0x7feb352d);
    let seed = (seed ^ (seed >> 15)).wrapping_mul(0x846ca68b);
    seed ^ (seed >> 16)
}

fn noise(seed: u32) -> f32 {
    (hash(seed) & 0xffff) as f32 / 65535.0
}

fn texture(color: [u8; 3], strength: f32, width: u32) -> Result<Vec<u8>> {
    let mut dds = Dds::new_dxgi(NewDxgiParams {
        height: width,
        width,
        depth: None,
        format: DxgiFormat::R8G8B8A8_UNorm,
        mipmap_levels: None,
        array_layers: None,
        caps2: None,
        is_cubemap: false,
        resource_dimension: D3D10ResourceDimension::Texture2D,
        alpha_mode: AlphaMode::Opaque,
    })?;
    for (index, pixel) in dds.data.chunks_exact_mut(4).enumerate() {
        let x = index as u32 % width;
        let y = index as u32 / width;
        let light = (noise(x + y * width) - 0.5) * strength
            + ((x as f32 * std::f32::consts::TAU / width as f32).sin()
                + (y as f32 * std::f32::consts::TAU / width as f32).cos())
                * strength
                * 0.15;
        let [r, g, b] = color.map(|channel| (f32::from(channel) + light).clamp(0.0, 255.0) as u8);
        pixel.copy_from_slice(&[r, g, b, 255]);
    }
    let mut bytes = Vec::new();
    dds.write(&mut bytes)?;
    Ok(bytes)
}

struct Scenery {
    materials: Vec<SceneryMaterial>,
    obstacles: Obstacles,
}

impl Scenery {
    fn new() -> Result<Self> {
        let materials = [
            ([90, 66, 49], 18.0),
            ([61, 92, 51], 33.0),
            ([80, 111, 58], 37.0),
            ([134, 128, 113], 28.0),
            ([213, 192, 155], 14.0),
            ([135, 76, 57], 32.0),
            ([239, 236, 218], 6.0),
            ([52, 53, 56], 7.0),
            ([195, 65, 43], 8.0),
            ([229, 186, 66], 8.0),
        ]
        .into_iter()
        .map(|(color, contrast)| {
            Ok(SceneryMaterial {
                texture: texture(color, contrast, 32)?,
                cells: BTreeMap::new(),
            })
        })
        .collect::<Result<_>>()?;
        Ok(Self {
            materials,
            obstacles: Obstacles::default(),
        })
    }

    fn face(&mut self, material: usize, points: [Vec3; 3], solid: bool) {
        let center = (points[0] + points[1] + points[2]) / 3.0;
        let cell = (center.xz() / SCENERY_CELL_SIZE).floor().as_ivec2();
        let normal = (points[1] - points[0])
            .cross(points[2] - points[0])
            .normalize_or_zero();
        self.materials[material]
            .cells
            .entry((cell.x, cell.y, true))
            .or_default()
            .extend(
                points
                    .into_iter()
                    .zip([Vec2::ZERO, Vec2::Y, Vec2::ONE])
                    .map(|(position, uv)| SceneryVertex {
                        vertex: StageVertex {
                            position,
                            normal,
                            uv,
                        },
                        billboard_offset: None,
                        prop: None,
                        pole_stump: false,
                    }),
            );
        if solid {
            self.obstacles.insert(points, None);
        }
    }

    fn quad(&mut self, material: usize, [a, b, c, d]: [Vec3; 4], solid: bool) {
        self.face(material, [a, b, c], solid);
        self.face(material, [a, c, d], solid);
    }

    fn box_mesh(&mut self, material: usize, base: [Vec3; 4], height: f32, solid: bool) {
        let top = base.map(|p| p + Vec3::Y * height);
        for i in 0..4 {
            let next = (i + 1) % 4;
            self.quad(material, [base[i], top[i], top[next], base[next]], solid);
        }
        self.quad(material, top, solid);
    }

    fn tree(&mut self, base: Vec3, height: f32, phase: f32) {
        let radius = height * 0.027;
        let trunk = std::array::from_fn(|i| {
            let angle = phase + i as f32 * std::f32::consts::FRAC_PI_2;
            base + vec3(angle.cos(), 0.0, angle.sin()) * radius
        });
        self.box_mesh(0, trunk, height * 0.54, false);
        self.obstacles.insert_trunk(base, height * 0.58, radius);
        for layer in 0..3 {
            let lower = height * (0.25 + layer as f32 * 0.18);
            let width = height * (0.22 - 0.046 * layer as f32);
            let tip = base + Vec3::Y * (lower + height * 0.39);
            let ring: [Vec3; 7] = std::array::from_fn(|index| {
                let angle = phase + index as f32 * std::f32::consts::TAU / 7.0;
                base + vec3(angle.cos() * width, lower, angle.sin() * width)
            });
            for index in 0..ring.len() {
                let next = (index + 1) % ring.len();
                let material = 1 + (index + layer) % 2;
                self.face(material, [ring[index], tip, ring[next]], false);
                self.face(1, [ring[next], base + Vec3::Y * lower, ring[index]], false);
            }
        }
    }

    fn house(&mut self, center: Vec3, station: Station, width: f32, depth: f32, height: f32) {
        let forward = station.forward().extend(0.0).xzy() * (width * 0.5);
        let side = station.lateral().extend(0.0).xzy() * (depth * 0.5);
        let base = [
            center - forward - side,
            center - forward + side,
            center + forward + side,
            center + forward - side,
        ];
        self.box_mesh(4, base, height, true);
        let [a, b, c, d] = base.map(|p| p + Vec3::Y * height);
        let ridge_a = (a + b) * 0.5 + Vec3::Y * 1.8;
        let ridge_b = (c + d) * 0.5 + Vec3::Y * 1.8;
        self.quad(5, [a, ridge_a, ridge_b, d], true);
        self.quad(5, [ridge_a, b, c, ridge_b], true);
        self.face(4, [a, b, ridge_a], true);
        self.face(4, [c, d, ridge_b], true);

        for facade in [[base[0], base[3]], [base[2], base[1]]] {
            let [a, b] = facade;
            let axis = (b - a).normalize();
            let outward = ((a + b) * 0.5 - center).normalize() * 0.025;
            for column in [0.23, 0.50, 0.77] {
                for floor in [0.68, 2.65] {
                    let p = a.lerp(b, column) + outward + Vec3::Y * floor;
                    let left = p - axis * 0.42;
                    let right = p + axis * 0.42;
                    self.quad(
                        7,
                        [left, left + Vec3::Y * 0.95, right + Vec3::Y * 0.95, right],
                        false,
                    );
                }
            }
        }
    }

    fn marker(&mut self, road: &Road, terrain: &Terrain, at: f32, finish: bool) {
        let station = road.station(at);
        let lateral = station.lateral().extend(0.0).xzy();
        let forward = station.forward().extend(0.0).xzy();
        let point = station.point.extend(0.0).xzy();
        let height = ground_height(road, terrain, station.point);
        let top = point + Vec3::Y * (height + 4.4);
        for side in [-1.0, 1.0] {
            let anchor = point + lateral * (side * 4.0);
            let base = anchor.with_y(ground_height(road, terrain, anchor.xz()) - 0.2);
            let u = lateral * 0.16;
            let v = forward * 0.18;
            self.box_mesh(
                7,
                [base - u - v, base - u + v, base + u + v, base + u - v],
                top.y - base.y,
                true,
            );
        }
        for row in 0..2 {
            for column in 0..16 {
                let p =
                    top + lateral * (-4.0 + column as f32 * 0.5) - Vec3::Y * (row as f32 * 0.39);
                let q = p + lateral * 0.5;
                let lower = Vec3::Y * 0.39;
                let material = if (column + row) % 2 == 0 {
                    6
                } else if finish {
                    7
                } else {
                    8
                };
                self.quad(material, [p, q, q - lower, p - lower], false);
            }
        }
        for i in 0..12 {
            let points = [
                station.point + station.lateral() * (-ROAD_HALF + i as f32 * ROAD_HALF / 6.0),
                station.point + station.lateral() * (-ROAD_HALF + (i + 1) as f32 * ROAD_HALF / 6.0),
            ];
            let [a, b, c, d] = [
                points[0],
                points[1],
                points[1] + station.forward() * 0.38,
                points[0] + station.forward() * 0.38,
            ]
            .map(|p| vec3(p.x, ground_height(road, terrain, p) + 0.022, p.y));
            self.quad(if i % 2 == 0 { 6 } else { 7 }, [a, d, c, b], false);
        }
    }
}

fn ground_height(road: &Road, terrain: &Terrain, point: Vec2) -> f32 {
    let probe = sample(road, point).point.y;
    terrain.ground(point, probe).map_or(probe, |hit| hit.height)
}

fn roadside(road: &Road, terrain: &Terrain) -> Result<Scenery> {
    let mut scene = Scenery::new()?;
    let village = 1518.0..1712.0;
    for (index, at) in (12..road.length as usize).step_by(8).enumerate() {
        let station = road.station(at as f32);
        let seed = index as u32 * 23;
        for (side_index, side) in [-1.0, 1.0].into_iter().enumerate() {
            let seed = seed + side_index as u32 * 9;
            let frequency = 0.43 + 0.28 * (station.distance * 0.009).cos();
            for (row, range) in [(0, 9.0..31.0), (1, 30.0..78.0)] {
                if village.contains(&station.distance) && row == 0
                    || noise(seed + row * 3) > frequency
                {
                    continue;
                }
                let offset = range.start + (range.end - range.start) * noise(seed + row * 3 + 1);
                let point = station.point
                    + station.lateral() * (side * offset)
                    + station.forward() * (8.0 * noise(seed + row * 3 + 2) - 4.0);
                if road
                    .nearest(point)
                    .is_some_and(|(_, distance)| distance < 6.8)
                {
                    continue;
                }
                let base = vec3(point.x, ground_height(road, terrain, point) - 0.12, point.y);
                scene.tree(
                    base,
                    5.4 + 7.1 * noise(seed + row * 3 + 7),
                    noise(seed + 11) * 6.0,
                );
            }
        }
    }

    for (index, at) in [1532.0, 1552.0, 1581.0, 1601.0, 1635.0, 1655.0, 1686.0]
        .into_iter()
        .enumerate()
    {
        let station = road.station(at);
        let side = if index % 2 == 0 { -1.0 } else { 1.0 };
        let center = station.point + station.lateral() * (side * (9.3 + (index % 3) as f32 * 1.8));
        let height = ground_height(road, terrain, center);
        scene.house(
            vec3(center.x, height - 0.75, center.y),
            station,
            8.0 + (index % 3) as f32 * 1.6,
            6.0,
            4.6 + (index % 2) as f32 * 0.9,
        );
    }

    for (start, end, side) in [
        (735, 792, -1.0),
        (1008, 1070, 1.0),
        (1500, 1551, -1.0),
        (1625, 1701, 1.0),
        (2250, 2340, -1.0),
    ] {
        for at in (start..end).step_by(3) {
            let [a, b] = [at, at + 3].map(|distance| {
                let station = road.station(distance as f32);
                let point = station.point + station.lateral() * (side * 4.05);
                vec3(point.x, ground_height(road, terrain, point) - 0.13, point.y)
            });
            let thickness = (b - a).xz().normalize().perp().extend(0.0).xzy() * 0.18;
            scene.box_mesh(
                3,
                [a - thickness, b - thickness, b + thickness, a + thickness],
                0.84,
                true,
            );
        }
    }

    for (at, side) in [
        (141.0, -1.0),
        (649.0, 1.0),
        (906.0, -1.0),
        (1490.0, 1.0),
        (1852.0, -1.0),
        (2180.0, 1.0),
    ] {
        let station = road.station(at);
        let point = station.point + station.lateral() * (side * 4.2);
        let base = vec3(point.x, ground_height(road, terrain, point), point.y);
        let d = Vec3::splat(0.06).with_y(0.0);
        scene.box_mesh(
            7,
            [
                base - d,
                base + vec3(d.x, 0.0, -d.z),
                base + d,
                base + vec3(-d.x, 0.0, d.z),
            ],
            1.33,
            false,
        );
        let center = base + Vec3::Y * 1.45;
        let edge = station.lateral().extend(0.0).xzy() * 0.36;
        scene.quad(
            9,
            [
                center - Vec3::Y * 0.34,
                center - edge,
                center + Vec3::Y * 0.34,
                center + edge,
            ],
            false,
        );
    }
    scene.marker(road, terrain, 0.0, false);
    scene.marker(road, terrain, road.length, true);
    Ok(scene)
}

pub(super) fn load(timed: bool) -> Result<DriveData> {
    let road = Road::new();
    let landscape = landscape(&road);
    let terrain = Terrain::from_geometry(
        landscape.vertices,
        SURFACES.into_iter().zip(landscape.faces),
    );
    let ground = terrain
        .ground(Vec2::ZERO, 14.0)
        .ok_or("Sol absent au départ du Col des Genêts")?;
    let Scenery {
        materials,
        obstacles,
    } = roadside(&road, &terrain)?;
    let ground_materials = landscape
        .mesh
        .into_iter()
        .zip([
            ([85, 83, 79], 36.0),
            ([148, 130, 102], 52.0),
            ([95, 113, 61], 65.0),
        ])
        .map(|(vertices, (color, contrast))| {
            Ok(GroundMaterial {
                texture: texture(color, contrast, 128)?,
                repeat: true,
                vertices,
            })
        })
        .collect::<Result<_>>()?;
    let route = timed.then(|| Route::authored(&road.gates)).transpose()?;
    Ok(DriveData {
        installed_stage: None,
        stage: StageModel {
            ground: ground_materials,
            scenery: materials,
            props: Vec::new(),
        },
        obstacles,
        terrain,
        position: vec3(0.0, ground.height, 0.0),
        heading: 0.0,
        ground,
        route,
    })
}

pub(super) fn sdk_example() -> Result<(Manifest, BTreeMap<String, Vec<u8>>)> {
    let road = Road::new();
    let data = load(false)?;
    let mut textures = BTreeMap::new();
    let mut layers = Vec::new();
    for ((name, surface), material) in ["Asphalte", "Accotement", "Herbe"]
        .into_iter()
        .zip(SURFACES)
        .zip(data.stage.ground)
    {
        let image = format!("terrain-{surface}.dds");
        textures.insert(image.clone(), material.texture);
        layers.push(Layer {
            name: name.to_owned(),
            kind: Kind::Terrain,
            surface: Some(surface),
            image: Some(image),
            repeat: material.repeat,
            utility_pole: None,
            vertices: material.vertices.into_iter().map(vertex).collect(),
        });
    }
    for (i, material) in data.stage.scenery.into_iter().enumerate() {
        let image = format!("decor-{i:02}.dds");
        textures.insert(image.clone(), material.texture);
        layers.push(Layer {
            name: format!("Décor {i:02}"),
            kind: Kind::Scenery,
            surface: None,
            image: Some(image),
            repeat: false,
            utility_pole: None,
            vertices: material
                .cells
                .into_values()
                .flatten()
                .map(|v| vertex(v.vertex))
                .collect(),
        });
    }
    layers.push(Layer {
        name: "Collisions fixes".to_owned(),
        kind: Kind::Collision,
        surface: None,
        image: None,
        repeat: false,
        utility_pole: None,
        vertices: data
            .obstacles
            .fixed_faces()
            .flatten()
            .map(|p| [p.x, p.y, p.z, 0.0, 0.0])
            .collect(),
    });
    let route = road
        .gates
        .iter()
        .map(|&(point, split, call)| Node {
            position: [point.x, ground_height(&road, &data.terrain, point), point.y],
            split,
            call,
        })
        .collect();

    Ok((
        Manifest {
            version: 1,
            id: "col-des-genets".to_owned(),
            name: NAME.to_owned(),
            start: data.position.to_array(),
            heading: data.heading,
            route,
            layers,
        },
        textures,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{
        BillboardBasis, Car, CarSetup, Controls, Replay, STEP, Tires, car_geometry,
    };

    #[test]
    fn france_route_has_continuous_asphalt_and_finishes_with_all_splits() -> Result<()> {
        let road = Road::new();
        let data = load(true)?;
        let mut route = data.route.expect("timed stage");
        let mut before = road.station(-1.0).point;
        let mut elapsed = 0.0;
        let mut calls = Vec::new();
        let mut finish = None;
        for metres in 0..=road.length as usize + 3 {
            let station = road.station(metres as f32);
            assert!(station.heading.is_finite());
            let center = data.terrain.ground(station.point, 30.0).expect("centre");
            for offset in [-2.05, -1.0, 0.0, 1.0, 2.05] {
                let point = station.point + station.lateral() * offset;
                let hit = data
                    .terrain
                    .ground(point, center.height)
                    .unwrap_or_else(|| panic!("ground missing at {metres} m, offset {offset}"));
                assert_eq!(hit.surface, ASPHALT, "{metres} m, offset {offset}");
                assert!(
                    hit.normal.y > 0.97,
                    "{metres} m, offset {offset}: {:?}",
                    hit.normal
                );
            }
            if let Some(word) = route.next_call(before, 21.0) {
                calls.push(word);
            }
            elapsed += 1.0 / 21.0;
            if route.update(before, station.point, elapsed) {
                finish = Some(metres);
                break;
            }
            before = station.point;
        }
        assert!(finish.is_some_and(|at| (road.length..=road.length + 1.0).contains(&(at as f32))));
        assert_eq!(route.split_times().len(), 3);
        assert!(
            route
                .split_times()
                .windows(2)
                .all(|times| times[0] < times[1])
        );
        assert_eq!(
            calls.len(),
            SECTIONS.iter().filter(|section| section.2 != 0).count()
        );
        assert!(calls.contains(&0x18) && calls.contains(&0x28));
        route.reset();
        assert_eq!(route.progress(), 0.0);
        assert!(route.split_times().is_empty());
        Ok(())
    }

    #[test]
    #[ignore = "requiert la Peugeot 206 de l’installation PC"]
    fn drives_the_206_from_start_to_finish_on_genets_sdk() -> Result<()> {
        drive_206_on_genets(load(true)?)
    }

    #[test]
    #[ignore = "requiert la 206 installée et le dossier réexporté par Blender dans CMR2_MAP_TEST"]
    fn drives_the_206_on_the_blender_sdk_round_trip() -> Result<()> {
        let folder =
            std::env::var_os("CMR2_MAP_TEST").ok_or("Indiquer le dossier dans CMR2_MAP_TEST")?;
        let folder = std::path::PathBuf::from(folder);
        let practice = super::super::map_sdk::drive_data(&folder, false, 3)?;
        let road = Road::new();
        let (at, offset) = road.nearest(practice.position.xz()).expect("before finish");
        assert!((road.length - 12.0..road.length).contains(&at));
        assert!(offset < 0.5);
        assert!(practice.route.is_none());
        assert!(super::super::map_sdk::drive_data(&folder, false, 4).is_err());
        drive_206_on_genets(super::super::map_sdk::drive_data(&folder, true, 0)?)
    }

    fn drive_206_on_genets(data: DriveData) -> Result<()> {
        let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
        let model = crate::decode(&game.join("Game/Cars/206a1N.c3d"))?;
        let textures = crate::decode(&game.join("Game/Cars/206a1.bfl"))?;
        let export = crate::car::export_206(&model, "peugeot-206.mtl")?;
        let materials = crate::car_materials(&export, &textures)?;
        let geometry = car_geometry(&export.obj, &materials)?;
        let road = Road::new();
        let mut route = data.route.expect("timed stage");
        let axles = geometry.axles;
        let mut car = Car::at_start(data.position, data.heading, data.ground, axles)
            .with_setup(CarSetup::with_tires(Tires::DryTarmac));
        let spawn = car;
        let mut replay = Replay::new(spawn);
        let obstacles = data.obstacles.at(BillboardBasis::new(Vec3::Z));
        let mut travelled = 0.0;
        let mut farthest: f32 = 0.0;
        let mut calls = Vec::new();
        for tick in 1..=40_000 {
            let before = car.position.xz();
            let (at, distance) = road.nearest(before).expect("in the stage corridor");
            assert!(
                at >= travelled - 4.0,
                "lost route at {at:.1} m after {travelled:.1} m"
            );
            travelled = at;
            farthest = farthest.max(distance);
            let speed = car.velocity.length();
            let forward = car.forward();
            let aim = (road.station(at + 7.0).point - before).normalize();
            let heading_error = aim.dot(-forward.perp()).atan2(aim.dot(forward));
            let speed_error = 11.0 - speed;
            let controls = Controls {
                accelerate: (0.24 + speed_error * 0.15).clamp(0.0, 0.75),
                brake: ((-speed_error - 1.0) * 0.08).clamp(0.0, 0.5),
                steer: (heading_error * 2.1).clamp(-1.0, 1.0),
                ..Default::default()
            };
            assert!(car.step(
                controls,
                &data.terrain,
                obstacles,
                &geometry.collider,
                axles
            ));
            if let Some(word) = route.next_call(before, speed) {
                calls.push(word);
            }
            let time = tick as f32 * STEP;
            let finished = route.update(before, car.position.xz(), time);
            replay.record(car, finished);
            if finished {
                assert_eq!(
                    calls.len(),
                    SECTIONS.iter().filter(|section| section.2 != 0).count()
                );
                assert_eq!(route.split_times().len(), 3);
                assert!(farthest < 1.5, "maximum deviation: {farthest:.2} m");
                let (start, eye, target, _, cut) = replay.frame(&data.terrain, &data.obstacles);
                assert_eq!(start.position, spawn.position);
                assert!(cut && (target - eye).length() > 1.0);
                assert!(!replay.frame(&data.terrain, &data.obstacles).4);
                assert!(!replay.advance(4.5));
                assert!(replay.frame(&data.terrain, &data.obstacles).4);
                assert!(replay.current_car().position.distance(start.position) > 15.0);
                replay.rewind();
                assert!(!replay.advance(time - 0.002));
                assert!(replay.current_car().position.distance(car.position) < 0.05);
                assert!(replay.advance(0.003));
                assert!(replay.current_car().position.distance(start.position) < 0.01);
                println!(
                    "Col des Genêts : {:.2} s, écart maximal {:.2} m, {} annonces",
                    tick as f32 * STEP,
                    farthest,
                    calls.len(),
                );
                return Ok(());
            }
            assert!(
                distance < 2.0,
                "left the road at {at:.1} m, offset {distance:.2} m"
            );
        }
        Err(format!("Arrivée non franchie après {travelled:.1} m").into())
    }
}
