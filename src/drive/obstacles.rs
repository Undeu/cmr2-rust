use super::props::{Prop, PropTransform};

use glam::*;

use super::{
    STEP,
    convex::{
        ContactManifoldPoint, ConvexHull, SolidCylinder, build_car_hulls,
        convex_vs_cylinder_contacts, convex_vs_triangle_manifold, convex_vs_triangle_sat,
        obb_corners_vs_cylinder_sweep, sweep_convex_vs_cylinder, sweep_convex_vs_triangle,
    },
    panels::{PANEL_COUNT, PanelId},
    suspension::WheelPose,
};
use std::{
    collections::{BTreeMap, HashMap},
    ops::Range,
    sync::OnceLock,
};

const CELL_SIZE: f32 = 8.0;
const AXIS_EPSILON: f32 = 1e-12;

#[derive(Clone, Copy)]
struct Bounds {
    min: Vec3,
    max: Vec3,
}

impl Bounds {
    const EMPTY: Self = Self {
        min: Vec3::splat(f32::INFINITY),
        max: Vec3::splat(f32::NEG_INFINITY),
    };

    fn triangle([a, b, c]: [Vec3; 3]) -> Self {
        Self {
            min: a.min(b).min(c),
            max: a.max(b).max(c),
        }
    }

    fn swept(self, travel: Vec3) -> Self {
        Self {
            min: self.min + travel.min(Vec3::ZERO),
            max: self.max + travel.max(Vec3::ZERO),
        }
    }

    fn cells(self) -> impl Iterator<Item = IVec2> {
        let min = cell(self.min);
        let max = cell(self.max);
        (min.x..=max.x).flat_map(move |x| (min.y..=max.y).map(move |z| ivec2(x, z)))
    }

    fn intersects(self, other: Self) -> bool {
        self.min.cmple(other.max).all() && self.max.cmpge(other.min).all()
    }

    fn merge(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    fn segment(from: Vec3, to: Vec3) -> Self {
        Self {
            min: from.min(to),
            max: from.max(to),
        }
    }
}

fn cell(point: Vec3) -> IVec2 {
    (point.xz() / CELL_SIZE).floor().as_ivec2()
}

#[derive(Clone, Copy)]
pub(super) struct Triangle {
    vertices: [Vec3; 3],
    edges: [Vec3; 3],
    normal: Vec3,
    bounds: Bounds,
}

impl Triangle {
    pub fn new(vertices: [Vec3; 3]) -> Option<Self> {
        let [a, b, c] = vertices;
        let edges = [b - a, c - b, a - c];
        let normal = edges[0].cross(edges[1]);
        (normal.length_squared() > AXIS_EPSILON).then(|| Self {
            vertices,
            edges,
            normal: normal.normalize(),
            bounds: Bounds::triangle(vertices),
        })
    }

    fn contains(&self, point: Vec3) -> bool {
        self.edges.iter().zip(self.vertices).all(|(&edge, start)| {
            edge.cross(point - start).dot(self.normal) >= -0.00001 * edge.length()
        })
    }

    pub fn particle_hit(&self, from: Vec3, to: Vec3) -> Option<ParticleHit> {
        if !self.bounds.intersects(Bounds::segment(from, to)) {
            return None;
        }
        let direction = to - from;
        let approach = self.normal.dot(direction);
        if approach.abs() < 1e-7 {
            return None;
        }
        let time = (self.vertices[0] - from).dot(self.normal) / approach;
        if !(0.0..=1.0).contains(&time) {
            return None;
        }
        let point = from + direction * time;
        self.contains(point).then_some(ParticleHit {
            time,
            point,
            normal: -approach.signum() * self.normal,
            surface_velocity: Vec3::ZERO,
        })
    }
}

pub(super) struct ParticleHit {
    pub time: f32,
    pub point: Vec3,
    pub normal: Vec3,
    pub surface_velocity: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct PanelObstacleHit {
    pub point: Vec3,
    pub normal: Vec3,
    pub time: f32,
}

impl ParticleHit {
    pub fn triangle(vertices: [Vec3; 3], from: Vec3, to: Vec3) -> Option<Self> {
        Triangle::new(vertices)?.particle_hit(from, to)
    }

    pub fn keep_first(first: &mut Option<Self>, candidate: Option<Self>) {
        if let Some(hit) = candidate
            && first.as_ref().is_none_or(|old| hit.time < old.time)
        {
            *first = Some(hit);
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct PartMount {
    pub wheel: Option<usize>,
    pub pivot: Vec3,
    pub panel: Option<usize>,
}

pub(super) struct CarCollider {
    mounts: Vec<PartMount>,
    faces: Vec<CarFace>,
    body_points: Vec<Vec3>,
    rigid_hulls: Vec<ConvexHull>,
    hull_radius: f32,
    nodes: Vec<CarNode>,
    part_roots: Vec<usize>,
    local_bounds: Vec<Bounds>,
    panel_transforms: [Option<Mat4>; PANEL_COUNT],
    radius: f32,
    scratch: std::cell::RefCell<SweptCarScratch>,
    solver_scratch: std::cell::RefCell<ScenerySolverScratch>,
}

#[derive(Default)]
pub(super) struct ScenerySolverScratch {
    pub broadphase: SceneryBroadphase,
    pub contacts: Vec<ContactManifoldPoint>,
    pub distinct_normals: Vec<Vec3>,
}

#[derive(Default)]
struct SweptCarScratch {
    transforms: Vec<Option<(Vec3, Quat)>>,
    faces: Vec<(Option<Triangle>, Bounds, usize)>,
    bounds: Vec<Bounds>,
}

impl SweptCarScratch {
    fn refit(&mut self, car: &CarCollider, pose: CarPose, travel: Vec3) {
        self.transforms.clear();
        self.transforms
            .extend(car.mounts.iter().map(|&mount| car.part_transform(pose, mount)));
        self.faces.clear();
        self.faces.extend(car.faces.iter().map(|face| {
            let Some((origin, rotation)) = self.transforms[face.part] else {
                return (None, Bounds::EMPTY, face.order);
            };
            let triangle = Triangle::new(face.vertices.map(|vertex| origin + rotation * vertex));
            let bounds = triangle
                .as_ref()
                .map_or(Bounds::EMPTY, |face| face.bounds.swept(travel));
            (triangle, bounds, face.order)
        }));
        // Refit the same hierarchy after moving the body and wheels. Children precede parents.
        self.bounds.clear();
        for node in &car.nodes {
            let node_bounds = match node {
                CarNode::Leaf(range) => self.faces[range.clone()]
                    .iter()
                    .fold(Bounds::EMPTY, |all, (_, bounds, _)| all.merge(*bounds)),
                CarNode::Branch(left, right) => self.bounds[*left].merge(self.bounds[*right]),
            };
            self.bounds.push(node_bounds);
        }
    }
}

struct CarFace {
    vertices: [Vec3; 3],
    part: usize,
    order: usize,
}

enum CarNode {
    Leaf(Range<usize>),
    Branch(usize, usize),
}

fn build_tree<T>(
    faces: &mut [T],
    start: usize,
    nodes: &mut Vec<CarNode>,
    center: &impl Fn(&T) -> Vec3,
) -> usize {
    let node = if faces.len() <= 8 {
        CarNode::Leaf(start..start + faces.len())
    } else {
        let bounds = faces.iter().map(center).fold(Bounds::EMPTY, |bounds, p| {
            bounds.merge(Bounds { min: p, max: p })
        });
        let span = bounds.max - bounds.min;
        let axis = if span.x >= span.y && span.x >= span.z {
            0
        } else if span.y >= span.z {
            1
        } else {
            2
        };
        let middle = faces.len() / 2;
        faces.select_nth_unstable_by(middle, |a, b| center(a)[axis].total_cmp(&center(b)[axis]));
        let (left, right) = faces.split_at_mut(middle);
        let left = build_tree(left, start, nodes, center);
        let right = build_tree(right, start + middle, nodes, center);
        CarNode::Branch(left, right)
    };
    let index = nodes.len();
    nodes.push(node);
    index
}

impl CarCollider {
    pub fn new(parts: impl IntoIterator<Item = (PartMount, Vec<[Vec3; 3]>)>) -> Self {
        let mut mounts: Vec<PartMount> = Vec::new();
        let mut groups: Vec<Vec<CarFace>> = Vec::new();
        let mut body_points = Vec::new();
        let mut rigid_triangles = Vec::new();
        let mut radius = 0.0_f32;
        let mut order = 0;
        let mirror_l = Some(PanelId::MirrorL.index());
        let mirror_r = Some(PanelId::MirrorR.index());
        for (mount, triangles) in parts {
            let part = mounts
                .iter()
                .position(|existing| {
                    existing.wheel == mount.wheel
                        && existing.panel == mount.panel
                        && (mount.wheel.is_none() || existing.pivot == mount.pivot)
                })
                .unwrap_or_else(|| {
                    mounts.push(mount);
                    groups.push(Vec::new());
                    mounts.len() - 1
                });
            let include_in_rigid_hull =
                mount.wheel.is_none() && mount.panel != mirror_l && mount.panel != mirror_r;
            for vertices in triangles {
                if include_in_rigid_hull {
                    rigid_triangles.push(vertices);
                }
                for point in vertices {
                    radius = radius.max(if mount.wheel.is_some() {
                        mount.pivot.length() + point.distance(mount.pivot)
                    } else {
                        if mount.panel.is_none() {
                            body_points.push(point);
                        }
                        point.length()
                    });
                }
                groups[part].push(CarFace {
                    vertices,
                    part,
                    order,
                });
                order += 1;
            }
        }
        let rigid_hulls = build_car_hulls(&rigid_triangles);
        let hull_radius = rigid_hulls
            .iter()
            .map(|hull| hull.bounding_radius)
            .fold(0.0_f32, f32::max);
        body_points.sort_unstable_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then_with(|| a.y.total_cmp(&b.y))
                .then_with(|| a.z.total_cmp(&b.z))
        });
        body_points.dedup();
        let mut faces = Vec::with_capacity(order);
        let mut nodes = Vec::new();
        let mut part_roots = Vec::new();
        for group in groups {
            let start = faces.len();
            faces.extend(group);
            part_roots.push(build_tree(
                &mut faces[start..],
                start,
                &mut nodes,
                &|face| face.vertices.iter().copied().sum::<Vec3>() / 3.0,
            ));
        }
        let mut subtrees = part_roots.iter().copied();
        if let Some(mut root) = subtrees.next() {
            for next in subtrees {
                nodes.push(CarNode::Branch(root, next));
                root = nodes.len() - 1;
            }
        }
        let mut local_bounds: Vec<Bounds> = Vec::with_capacity(nodes.len());
        for node in &nodes {
            local_bounds.push(match node {
                CarNode::Leaf(range) => faces[range.clone()]
                    .iter()
                    .fold(Bounds::EMPTY, |bounds, face| {
                        bounds.merge(Bounds::triangle(face.vertices))
                    }),
                CarNode::Branch(left, right) => local_bounds[*left].merge(local_bounds[*right]),
            });
        }
        Self {
            mounts,
            faces,
            body_points,
            rigid_hulls,
            hull_radius,
            nodes,
            part_roots,
            local_bounds,
            panel_transforms: [Some(Mat4::IDENTITY); PANEL_COUNT],
            radius,
            scratch: std::cell::RefCell::new(SweptCarScratch::default()),
            solver_scratch: std::cell::RefCell::new(ScenerySolverScratch::default()),
        }
    }

    pub(super) fn solver_scratch(&self) -> std::cell::RefMut<'_, ScenerySolverScratch> {
        self.solver_scratch.borrow_mut()
    }

    pub(super) fn hull_world_bounds(&self, pos: Vec3, rot: Quat) -> (Vec3, Vec3) {
        let mut min_p = Vec3::splat(f32::INFINITY);
        let mut max_p = Vec3::splat(f32::NEG_INFINITY);
        for hull in &self.rigid_hulls {
            let (mn, mx) = hull.world_bounds(pos, rot);
            min_p = min_p.min(mn);
            max_p = max_p.max(mx);
        }
        (min_p, max_p)
    }

    pub(super) fn rigid_hulls(&self) -> &[ConvexHull] {
        &self.rigid_hulls
    }

    pub(super) fn hull_radius(&self) -> f32 {
        self.hull_radius
    }

    #[cfg(test)]
    pub(super) fn hull_local_bounds(&self) -> (Vec3, Vec3) {
        let bounds = self.rigid_hulls.iter().fold(Bounds::EMPTY, |b, h| {
            b.merge(Bounds {
                min: h.local_min,
                max: h.local_max,
            })
        });
        (bounds.min, bounds.max)
    }

    pub fn set_panel_transforms(&mut self, transforms: [Option<Mat4>; PANEL_COUNT]) {
        self.panel_transforms = transforms;
    }

    fn part_transform(&self, pose: CarPose, mount: PartMount) -> Option<(Vec3, Quat)> {
        if let Some(panel) = mount.panel {
            let local = self.panel_transforms[panel]?;
            let (_, local_rot, local_pos) = local.to_scale_rotation_translation();
            return Some((
                pose.position + pose.rotation * local_pos,
                (pose.rotation * local_rot).normalize(),
            ));
        }
        Some(pose.part_transform(mount))
    }

    pub fn body_points(&self) -> &[Vec3] {
        &self.body_points
    }

    pub fn particle_motion(&self, before: CarPose, after: CarPose) -> CarParticleMotion<'_> {
        let parts = self
            .mounts
            .iter()
            .map(|&mount| {
                let (b_pos, b_rot) = self.part_transform(before, mount)?;
                let (a_pos, a_rot) = self.part_transform(after, mount)?;
                Some(ParticleMotion {
                    before: ParticleFrame::new(b_pos, Mat3::from_quat(b_rot)),
                    after: ParticleFrame::new(a_pos, Mat3::from_quat(a_rot)),
                })
            })
            .collect();
        CarParticleMotion { car: self, parts }
    }
}

pub(super) struct CarParticleMotion<'a> {
    car: &'a CarCollider,
    parts: Vec<Option<ParticleMotion>>,
}

impl CarParticleMotion<'_> {
    pub fn cast(&self, from: Vec3, to: Vec3) -> Option<ParticleHit> {
        let mut first = None;
        for (&root, motion) in self.car.part_roots.iter().zip(&self.parts) {
            let Some(motion) = motion else {
                continue;
            };
            let (start, end) = motion.segment(from, to);
            let mut local_hit = None;
            self.cast_node(
                root,
                Bounds::segment(start, end),
                start,
                end,
                &mut local_hit,
            );
            ParticleHit::keep_first(
                &mut first,
                local_hit.map(|hit| motion.to_world(hit, from, to)),
            );
        }
        first
    }

    fn cast_node(
        &self,
        node: usize,
        bounds: Bounds,
        from: Vec3,
        to: Vec3,
        hit: &mut Option<ParticleHit>,
    ) {
        if !bounds.intersects(self.car.local_bounds[node]) {
            return;
        }
        match &self.car.nodes[node] {
            CarNode::Leaf(range) => {
                for face in &self.car.faces[range.clone()] {
                    ParticleHit::keep_first(hit, ParticleHit::triangle(face.vertices, from, to));
                }
            }
            CarNode::Branch(a, b) => {
                self.cast_node(*a, bounds, from, to, hit);
                self.cast_node(*b, bounds, from, to, hit);
            }
        }
    }
}

struct ParticleFrame {
    position: Vec3,
    axes: Mat3,
    inverse: Mat3,
}

impl ParticleFrame {
    fn new(position: Vec3, axes: Mat3) -> Self {
        Self {
            position,
            axes,
            inverse: axes.inverse(),
        }
    }

    fn prop(pose: Option<PropTransform>) -> Self {
        pose.map_or_else(
            || Self::new(Vec3::ZERO, Mat3::IDENTITY),
            |pose| Self::new(pose.position - pose.axes * pose.origin, pose.axes),
        )
    }
}

struct ParticleMotion {
    before: ParticleFrame,
    after: ParticleFrame,
}

impl ParticleMotion {
    fn segment(&self, from: Vec3, to: Vec3) -> (Vec3, Vec3) {
        (
            self.before.inverse * (from - self.before.position),
            self.after.inverse * (to - self.after.position),
        )
    }

    fn to_world(&self, hit: ParticleHit, from: Vec3, to: Vec3) -> ParticleHit {
        let prior = self.before.position + self.before.axes * hit.point;
        let current = self.after.position + self.after.axes * hit.point;
        let before_normal = self.before.inverse.transpose() * hit.normal;
        let after_normal = self.after.inverse.transpose() * hit.normal;
        ParticleHit {
            point: from.lerp(to, hit.time),
            normal: before_normal
                .lerp(after_normal, hit.time)
                .normalize_or_zero(),
            surface_velocity: (current - prior) / STEP,
            ..hit
        }
    }
}

struct SweptCar<'a, 's> {
    nodes: &'a [CarNode],
    bounds: &'s [Bounds],
    faces: &'s [(Option<Triangle>, Bounds, usize)],
}

impl SweptCar<'_, '_> {
    fn any_face(
        &self,
        node: usize,
        bounds: Bounds,
        test: &mut impl FnMut(&Triangle, usize) -> bool,
    ) -> bool {
        if !self.bounds[node].intersects(bounds) {
            return false;
        }
        match &self.nodes[node] {
            CarNode::Leaf(range) => self.faces[range.clone()]
                .iter()
                .any(|(face, swept, order)| {
                    swept.intersects(bounds) && face.as_ref().is_some_and(|face| test(face, *order))
                }),
            CarNode::Branch(left, right) => {
                self.any_face(*left, bounds, test) || self.any_face(*right, bounds, test)
            }
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct CarPose {
    pub position: Vec3,
    pub rotation: Quat,
    pub wheels: [WheelPose; 4],
}

impl CarPose {
    pub fn interpolate(self, next: Self, fraction: f32) -> Self {
        Self {
            position: self.position.lerp(next.position, fraction),
            rotation: self.rotation.slerp(next.rotation, fraction),
            wheels: std::array::from_fn(|i| WheelPose {
                offset: self.wheels[i].offset.lerp(next.wheels[i].offset, fraction),
                rotation: self.wheels[i]
                    .rotation
                    .slerp(next.wheels[i].rotation, fraction),
            }),
        }
    }

    pub fn part_transform(self, mount: PartMount) -> (Vec3, Quat) {
        let Some(index) = mount.wheel else {
            return (self.position, self.rotation);
        };
        let wheel = self.wheels[index];
        let rotation = self.rotation * wheel.rotation;
        let origin = self.position
            + self.rotation * (mount.pivot + wheel.offset - wheel.rotation * mount.pivot);
        (origin, rotation)
    }
}

#[derive(Clone, Copy)]
pub(super) struct BillboardBasis {
    right: Vec3,
    forward: Vec3,
}

impl BillboardBasis {
    pub fn new(forward: Vec3) -> Self {
        Self {
            right: Vec3::Y.cross(forward),
            forward,
        }
    }

    pub fn transform(self, offset: Vec3) -> Vec3 {
        self.right * offset.x + Vec3::Y * offset.y + self.forward * offset.z
    }

    pub fn right(self) -> Vec3 {
        self.right
    }

    pub fn forward(self) -> Vec3 {
        self.forward
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum AcousticMaterial {
    Wall,
    Wood,
    Foliage,
}

#[derive(Clone, Copy, PartialEq)]
enum ObstacleKind {
    Fixed,
    AcousticTrunk,
    Prop(usize),
    Pole(usize, bool),
    Brush,
}

struct ObstacleFace {
    triangle: Triangle,
    billboard_anchor: Option<Vec3>,
    trunk_center: Option<Vec2>,
    bounds: Bounds,
    kind: ObstacleKind,
}

impl ObstacleFace {
    fn particle_bounds(&self) -> Bounds {
        // Pole cells used by the chassis include their full bending margin. A particle
        // tests the rest mesh here and the transformed mesh separately when it moves.
        if self.billboard_anchor.is_some() {
            self.bounds
        } else {
            self.triangle.bounds
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Impact {
    pub time: f32,
    pub normal: Vec3,
    pub response_normal: Vec3,
    pub point: Vec3,
}

#[derive(Clone, Copy)]
struct Sweep {
    time: f32,
    normal: Vec3,
}

struct TriangleContact {
    sweep: Sweep,
    moving: Triangle,
    fixed: Triangle,
    prop: Option<usize>,
}

enum PropGeometry {
    Disabled,
    Fixed,
    Moved(PropTransform),
}

#[derive(Default)]
pub(super) struct SceneryBroadphase {
    pub trunks: Vec<usize>,
    pub faces: Vec<usize>,
}

#[derive(Default)]
pub(super) struct Obstacles {
    faces: Vec<ObstacleFace>,
    trunks: Vec<SolidCylinder>,
    cells: HashMap<IVec2, Vec<usize>>,
    trunk_cells: HashMap<IVec2, Vec<usize>>,
    prop_cells: HashMap<IVec2, Vec<usize>>,
    pole_cells: HashMap<IVec2, Vec<usize>>,
    brush_cells: HashMap<IVec2, Vec<usize>>,
    movable_faces: HashMap<usize, (Bounds, Vec<usize>)>,
    particle_tree: OnceLock<SceneryParticleTree>,
    particle_primitives: Vec<(Vec3, crate::gfx::GpuObstaclePrimitive)>,
    primitive_cells: HashMap<IVec2, Vec<usize>>,
}

impl Obstacles {
    #[cfg(test)]
    pub fn face_count(&self) -> usize {
        self.faces.len()
    }

    #[cfg(test)]
    pub fn brush_face_count(&self) -> usize {
        self.faces
            .iter()
            .filter(|f| f.kind == ObstacleKind::Brush)
            .count()
    }

    #[cfg(test)]
    pub fn prop_face_count(&self) -> usize {
        self.faces
            .iter()
            .filter(|f| matches!(f.kind, ObstacleKind::Prop(_)))
            .count()
    }

    pub fn prepare_particle_casts(&self) {
        self.particle_tree();
    }

    fn particle_tree(&self) -> &SceneryParticleTree {
        self.particle_tree
            .get_or_init(|| SceneryParticleTree::new(&self.faces))
    }

    pub fn acoustic_faces(&self) -> impl Iterator<Item = ([Vec3; 3], AcousticMaterial)> + '_ {
        self.faces.iter().filter_map(|face| {
            if face.billboard_anchor.is_some() {
                return None;
            }
            let material = match face.kind {
                ObstacleKind::AcousticTrunk => AcousticMaterial::Wood,
                ObstacleKind::Fixed if face.trunk_center.is_some() => AcousticMaterial::Wood,
                ObstacleKind::Fixed => AcousticMaterial::Wall,
                ObstacleKind::Brush => AcousticMaterial::Foliage,
                _ => return None,
            };
            Some((face.triangle.vertices, material))
        })
    }

    pub fn insert_trunk(&mut self, base: Vec3, height: f32, radius: f32) {
        let cyl = SolidCylinder {
            base,
            top_y: base.y + height,
            radius,
        };
        let trunk_idx = self.trunks.len();
        self.trunks.push(cyl);
        let trunk_bounds = Bounds {
            min: vec3(base.x - radius, base.y, base.z - radius),
            max: vec3(base.x + radius, base.y + height, base.z + radius),
        };
        for c in trunk_bounds.cells() {
            self.trunk_cells.entry(c).or_default().push(trunk_idx);
        }
        // Tessellated cylinder is kept ONLY for Steam Audio acoustic_faces() and particle_tree.
        self.insert_cylinder(base, height, radius, ObstacleKind::AcousticTrunk);
        let top = base + Vec3::Y * height.max(0.5);
        let prim = crate::gfx::GpuObstaclePrimitive {
            obs_a: [base.x, base.y, base.z, radius.max(0.05)],
            obs_b: [top.x, top.y, top.z, 0.35],
        };
        let idx = self.particle_primitives.len();
        self.particle_primitives.push((base + Vec3::Y * (height * 0.5), prim));
        let c = cell(base);
        self.primitive_cells.entry(c).or_default().push(idx);
    }

    pub fn nearby_particle_primitives(
        &self,
        center: Vec3,
        radius: f32,
        max_count: usize,
    ) -> Vec<crate::gfx::GpuObstaclePrimitive> {
        if self.particle_primitives.is_empty() || max_count == 0 {
            return Vec::new();
        }
        let r2 = radius * radius;
        let min_c = cell(center - Vec3::splat(radius));
        let max_c = cell(center + Vec3::splat(radius));
        let mut hits: Vec<(f32, crate::gfx::GpuObstaclePrimitive)> = Vec::new();
        for cx in min_c.x..=max_c.x {
            for cz in min_c.y..=max_c.y {
                if let Some(list) = self.primitive_cells.get(&ivec2(cx, cz)) {
                    for &idx in list {
                        let (pos, prim) = self.particle_primitives[idx];
                        let d2 = pos.distance_squared(center);
                        if d2 <= r2 {
                            hits.push((d2, prim));
                        }
                    }
                }
            }
        }
        hits.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        hits.truncate(max_count);
        hits.into_iter().map(|(_, p)| p).collect()
    }

    pub fn insert_shrub(&mut self, prop: usize, base: Vec3, height: f32, radius: f32) {
        self.insert_cylinder(base, height, radius, ObstacleKind::Prop(prop));
    }

    fn insert_cylinder(&mut self, base: Vec3, height: f32, radius: f32, kind: ObstacleKind) {
        const SIDES: usize = 16;
        let ring: [Vec3; SIDES] = std::array::from_fn(|side| {
            let (sin, cos) = (side as f32 * std::f32::consts::TAU / SIDES as f32).sin_cos();
            base + vec3(cos * radius, 0.0, sin * radius)
        });
        let top = Vec3::Y * height;
        for side in 0..SIDES {
            let a = ring[side];
            let b = ring[(side + 1) % SIDES];
            self.insert_face([a, b, a + top], None, Some(base.xz()), kind, 0.0);
            self.insert_face([b, b + top, a + top], None, Some(base.xz()), kind, 0.0);
            self.insert_face([a + top, b + top, base + top], None, None, kind, 0.0);
        }
    }

    pub fn insert(&mut self, vertices: [Vec3; 3], billboard_anchor: Option<Vec3>) {
        self.insert_face(vertices, billboard_anchor, None, ObstacleKind::Fixed, 0.0);
    }

    pub fn insert_prop(&mut self, prop: usize, vertices: [Vec3; 3]) {
        self.insert_face(vertices, None, None, ObstacleKind::Prop(prop), 0.0);
    }

    pub fn insert_pole(&mut self, prop: usize, vertices: [Vec3; 3], foot: Vec3, stump: bool) {
        let radius = vertices
            .iter()
            .map(|point| point.distance(foot))
            .fold(0.0, f32::max);
        let margin = 2.0 * radius * (super::poles::MAX_LEAN * 0.5).sin();
        self.insert_face(
            vertices,
            None,
            None,
            ObstacleKind::Pole(prop, stump),
            margin,
        );
    }

    pub fn insert_brush(&mut self, vertices: [Vec3; 3]) {
        self.insert_face(vertices, None, None, ObstacleKind::Brush, 0.0);
    }

    fn insert_face(
        &mut self,
        vertices: [Vec3; 3],
        billboard_anchor: Option<Vec3>,
        trunk_center: Option<Vec2>,
        kind: ObstacleKind,
        margin: f32,
    ) {
        let Some(triangle) = Triangle::new(vertices) else {
            return;
        };
        let bounds = billboard_anchor.map_or(triangle.bounds, |anchor| {
            let radius = vertices
                .iter()
                .map(|vertex| vertex.xz().length())
                .fold(0.0, f32::max);
            Bounds {
                min: anchor + vec3(-radius, triangle.bounds.min.y, -radius),
                max: anchor + vec3(radius, triangle.bounds.max.y, radius),
            }
        });
        let bounds = Bounds {
            min: bounds.min - Vec3::splat(margin),
            max: bounds.max + Vec3::splat(margin),
        };
        let index = self.faces.len();
        self.particle_tree.take();
        match kind {
            ObstacleKind::Fixed => {
                for cell in bounds.cells() {
                    self.cells.entry(cell).or_default().push(index);
                }
            }
            ObstacleKind::AcousticTrunk => {
                // Intentionally excluded from `self.cells` so chassis physics uses analytical cylinders.
            }
            ObstacleKind::Prop(_) => {
                for cell in bounds.cells() {
                    self.prop_cells.entry(cell).or_default().push(index);
                }
            }
            ObstacleKind::Pole(..) => {
                for cell in bounds.cells() {
                    self.pole_cells.entry(cell).or_default().push(index);
                }
            }
            ObstacleKind::Brush => {
                for cell in bounds.cells() {
                    self.brush_cells.entry(cell).or_default().push(index);
                }
            }
        }
        if let ObstacleKind::Prop(id) | ObstacleKind::Pole(id, _) = kind {
            let (bounds, faces) = self
                .movable_faces
                .entry(id)
                .or_insert((Bounds::EMPTY, Vec::new()));
            *bounds = bounds.merge(triangle.bounds);
            faces.push(index);
        }
        if kind == ObstacleKind::Fixed
            && billboard_anchor.is_none()
            && trunk_center.is_none()
            && triangle.normal.y.abs() < 0.72
        {
            let half = (triangle.bounds.max - triangle.bounds.min) * 0.5;
            if half.y > 0.25 && half.x.max(half.z) < 6.0 && half.y < 8.0 {
                let center = (triangle.bounds.min + triangle.bounds.max) * 0.5;
                let c = cell(center);
                let bucket = self.primitive_cells.entry(c).or_default();
                // Merge nearby wall faces into one compact box per cell to avoid flooding the 16-slot GPU list.
                let merged = bucket.iter().copied().find_map(|pi| {
                    let (_, prim) = self.particle_primitives[pi];
                    (prim.obs_a[3] < 0.0
                        && Vec3::from_array([prim.obs_a[0], prim.obs_a[1], prim.obs_a[2]])
                            .distance_squared(center)
                            < 4.0)
                        .then_some(pi)
                });
                if let Some(pi) = merged {
                    let (_, prim) = &mut self.particle_primitives[pi];
                    let old_c = Vec3::from_array([prim.obs_a[0], prim.obs_a[1], prim.obs_a[2]]);
                    let old_h = Vec3::from_array([prim.obs_b[0], prim.obs_b[1], prim.obs_b[2]]);
                    let min_p = (old_c - old_h).min(triangle.bounds.min);
                    let max_p = (old_c + old_h).max(triangle.bounds.max);
                    let nc = (min_p + max_p) * 0.5;
                    let nh = ((max_p - min_p) * 0.5).max(Vec3::splat(0.1));
                    prim.obs_a = [nc.x, nc.y, nc.z, -1.0];
                    prim.obs_b = [nh.x, nh.y, nh.z, 0.35];
                    self.particle_primitives[pi].0 = nc;
                } else {
                    let nh = half.max(Vec3::splat(0.1));
                    let pi = self.particle_primitives.len();
                    self.particle_primitives.push((
                        center,
                        crate::gfx::GpuObstaclePrimitive {
                            obs_a: [center.x, center.y, center.z, -1.0],
                            obs_b: [nh.x, nh.y, nh.z, 0.35],
                        },
                    ));
                    bucket.push(pi);
                }
            }
        }
        self.faces.push(ObstacleFace {
            triangle,
            billboard_anchor,
            trunk_center,
            bounds,
            kind,
        });
    }

    pub fn at(&self, billboard: BillboardBasis) -> NearbyObstacles<'_> {
        NearbyObstacles {
            world: self,
            billboard,
        }
    }

    #[allow(dead_code)]
    pub fn hit_prop(
        &self,
        car: &CarCollider,
        pose: CarPose,
        travel: Vec3,
        enabled: impl Fn(usize) -> bool,
    ) -> Option<(usize, Vec3)> {
        let (id, hit) = self.hit_prop_impact(car, pose, travel, enabled)?;
        Some((id, hit.point))
    }

    pub fn hit_prop_impact(
        &self,
        car: &CarCollider,
        pose: CarPose,
        travel: Vec3,
        enabled: impl Fn(usize) -> bool,
    ) -> Option<(usize, Impact)> {
        self.hit_movable(car, pose, travel, &self.prop_cells, |id| {
            if enabled(id) {
                PropGeometry::Fixed
            } else {
                PropGeometry::Disabled
            }
        })
    }

    pub fn hit_pole(
        &self,
        car: &CarCollider,
        pose: CarPose,
        travel: Vec3,
        transform: impl Fn(usize) -> Option<Option<PropTransform>>,
    ) -> Option<(usize, Impact)> {
        self.hit_movable(car, pose, travel, &self.pole_cells, |id| {
            match transform(id) {
                Some(Some(placement)) => PropGeometry::Moved(placement),
                Some(None) => PropGeometry::Fixed,
                None => PropGeometry::Disabled,
            }
        })
    }

    fn hit_movable(
        &self,
        car: &CarCollider,
        pose: CarPose,
        travel: Vec3,
        cells: &HashMap<IVec2, Vec<usize>>,
        placement: impl Fn(usize) -> PropGeometry,
    ) -> Option<(usize, Impact)> {
        if cells.is_empty() {
            return None;
        }
        let contact = self.at(BillboardBasis::new(Vec3::Z)).contacts(
            car,
            pose,
            travel,
            cells,
            Some(&placement),
        )?;
        let time = contact.sweep.time.max(0.0);
        let point = contact_point(contact.moving, contact.fixed, travel * time);
        let toward_car = pose.position + travel * time - point;
        let face_normal = contact.fixed.normal;
        let response_normal = if face_normal.dot(toward_car) >= 0.0 {
            face_normal
        } else {
            -face_normal
        };
        Some((
            contact.prop?,
            Impact {
                time,
                point,
                normal: contact.sweep.normal,
                response_normal,
            },
        ))
    }

    pub fn brush_contact(
        &self,
        car: &CarCollider,
        before: CarPose,
        after: CarPose,
    ) -> Option<Vec3> {
        if self.brush_cells.is_empty() {
            return None;
        }
        let nearby = self.at(BillboardBasis::new(Vec3::Z));
        let travel = after.position - before.position;
        if let Some(hit) = nearby.contacts(car, before, travel, &self.brush_cells, None) {
            return Some(contact_point(
                hit.moving,
                hit.fixed,
                travel * hit.sweep.time,
            ));
        }
        let hit = nearby.contacts(car, after, Vec3::ZERO, &self.brush_cells, None)?;
        Some(contact_point(hit.moving, hit.fixed, Vec3::ZERO))
    }
}

#[derive(Clone, Copy)]
pub(super) struct NearbyObstacles<'a> {
    world: &'a Obstacles,
    billboard: BillboardBasis,
}

impl<'a> NearbyObstacles<'a> {
    pub fn particle_motion(self, props: &[Prop]) -> SceneryParticleMotion<'a> {
        let mut moving = BTreeMap::new();
        for (id, prop) in props.iter().enumerate() {
            let after = prop.transform(self.billboard, 1.0);
            let before = prop.transform(self.billboard, 0.0);
            if let Some(pose) = after.or(before) {
                moving.insert(
                    id,
                    (
                        pose.detached,
                        ParticleMotion {
                            before: ParticleFrame::prop(before),
                            after: ParticleFrame::prop(after),
                        },
                    ),
                );
            }
        }
        SceneryParticleMotion {
            nearby: self,
            moving,
            tree: self.world.particle_tree(),
        }
    }

    pub fn query_broadphase(&self, min: Vec3, max: Vec3, out: &mut SceneryBroadphase) {
        out.trunks.clear();
        out.faces.clear();
        let query = Bounds { min, max };
        for current_cell in query.cells() {
            if let Some(indices) = self.world.trunk_cells.get(&current_cell) {
                for &ti in indices {
                    let cyl = self.world.trunks[ti];
                    let tb = Bounds {
                        min: vec3(cyl.base.x - cyl.radius, cyl.base.y, cyl.base.z - cyl.radius),
                        max: vec3(cyl.base.x + cyl.radius, cyl.top_y, cyl.base.z + cyl.radius),
                    };
                    if query.intersects(tb) {
                        out.trunks.push(ti);
                    }
                }
            }
            if let Some(indices) = self.world.cells.get(&current_cell) {
                for &fi in indices {
                    if query.intersects(self.world.faces[fi].bounds) {
                        out.faces.push(fi);
                    }
                }
            }
        }
        out.trunks.sort_unstable();
        out.trunks.dedup();
        out.faces.sort_unstable();
        out.faces.dedup();
    }

    pub fn collect_contacts(
        &self,
        car: &CarCollider,
        pose: CarPose,
        broadphase: &SceneryBroadphase,
        out: &mut Vec<ContactManifoldPoint>,
    ) {
        out.clear();
        let hulls = car.rigid_hulls();
        if hulls.is_empty() || (broadphase.trunks.is_empty() && broadphase.faces.is_empty()) {
            return;
        }
        let inv_rot = pose.rotation.conjugate();
        let mut local_pts: Vec<ContactManifoldPoint> = Vec::new();

        for hull in hulls {
            let (hull_min, hull_max) = hull.world_bounds(pose.position, pose.rotation);
            let hull_bounds = Bounds {
                min: hull_min,
                max: hull_max,
            };

            // 1. Exact analytical convex hull <-> solid vertical cylinder (trees).
            for &ti in &broadphase.trunks {
                let cyl = self.world.trunks[ti];
                let tb = Bounds {
                    min: vec3(cyl.base.x - cyl.radius, cyl.base.y, cyl.base.z - cyl.radius),
                    max: vec3(cyl.base.x + cyl.radius, cyl.top_y, cyl.base.z + cyl.radius),
                };
                if hull_bounds.intersects(tb) {
                    convex_vs_cylinder_contacts(hull, pose.position, pose.rotation, cyl, out);
                }
            }

            // 2. Exact convex hull <-> fixed scenery triangles with smooth internal edge filtering.
            for &fi in &broadphase.faces {
                let obstacle = &self.world.faces[fi];
                if !hull_bounds.intersects(obstacle.bounds) {
                    continue;
                }
                let transformed;
                let fixed = if let Some(anchor) = obstacle.billboard_anchor {
                    transformed = Triangle::new(
                        obstacle
                            .triangle
                            .vertices
                            .map(|offset| anchor + self.billboard.transform(offset)),
                    );
                    let Some(triangle) = &transformed else {
                        continue;
                    };
                    triangle
                } else {
                    &obstacle.triangle
                };
                let tri_local = fixed.vertices.map(|v| inv_rot * (v - pose.position));
                let tri_normal_local = (inv_rot * fixed.normal).normalize_or_zero();
                if tri_normal_local == Vec3::ZERO {
                    continue;
                }
                let Some(sat) = convex_vs_triangle_sat(hull, tri_local, tri_normal_local) else {
                    continue;
                };

                let mut chosen_normal_local = sat.normal_local;
                let mut chosen_depth = sat.depth;

                // Filter internal seam edges between adjacent coplanar/smooth fixed triangles,
                // while preserving upward (+Y) support on guardrail tops.
                if obstacle.kind == ObstacleKind::Fixed
                    && obstacle.billboard_anchor.is_none()
                    && sat.normal_local.dot(tri_normal_local).abs() < 0.90
                {
                    let normal_world = pose.rotation * sat.normal_local;
                    let face_normal_world = pose.rotation * sat.face_normal_local;
                    let preserve_guardrail_top =
                        face_normal_world.y.abs() < 0.45 && normal_world.y > 0.55;
                    if !preserve_guardrail_top
                        && sat.face_depth <= sat.depth * 3.5 + 0.06
                    {
                        let hint_local = (tri_local[0] + tri_local[1] + tri_local[2]) / 3.0;
                        let hint_world = closest_point_on_triangle(
                            pose.position + pose.rotation * hint_local,
                            fixed.vertices,
                        );
                        // Also check closest point on triangle to car position for long walls.
                        let near_car_world =
                            closest_point_on_triangle(pose.position, fixed.vertices);
                        if self.has_smooth_neighbor(fi, fixed, near_car_world)
                            || self.has_smooth_neighbor(fi, fixed, hint_world)
                        {
                            chosen_normal_local = sat.face_normal_local;
                            chosen_depth = sat.face_depth;
                        }
                    }
                }

                local_pts.clear();
                convex_vs_triangle_manifold(
                    hull,
                    tri_local,
                    tri_normal_local,
                    chosen_normal_local,
                    chosen_depth,
                    &mut local_pts,
                );
                for c in &local_pts {
                    out.push(ContactManifoldPoint {
                        point: pose.position + pose.rotation * c.point,
                        normal: (pose.rotation * c.normal).normalize_or_zero(),
                        depth: c.depth,
                    });
                }
            }
        }

        if out.is_empty() {
            return;
        }
        // Deduplicate close contacts with matching normals, keeping the deepest one.
        let mut deduped: Vec<ContactManifoldPoint> = Vec::with_capacity(out.len().min(16));
        for &c in out.iter() {
            if c.normal == Vec3::ZERO {
                continue;
            }
            if let Some(existing) = deduped.iter_mut().find(|e| {
                e.point.distance_squared(c.point) < 0.08 * 0.08 && e.normal.dot(c.normal) > 0.90
            }) {
                if c.depth > existing.depth {
                    *existing = c;
                }
            } else {
                deduped.push(c);
            }
        }
        deduped.sort_unstable_by(|a, b| b.depth.total_cmp(&a.depth));
        deduped.truncate(16);
        *out = deduped;
    }

    pub fn cast(self, car: &CarCollider, pose: CarPose, travel: Vec3) -> Option<Impact> {
        if travel == Vec3::ZERO {
            return None;
        }
        let hulls = car.rigid_hulls();
        if hulls.is_empty() {
            return None;
        }
        let radius = Vec3::splat(car.hull_radius() + 0.05);
        let car_bounds = Bounds {
            min: pose.position - radius,
            max: pose.position + radius,
        }
        .swept(travel);
        let mut broad = SceneryBroadphase::default();
        self.query_broadphase(car_bounds.min, car_bounds.max, &mut broad);
        if broad.trunks.is_empty() && broad.faces.is_empty() {
            return None;
        }
        let inv_rot = pose.rotation.conjugate();
        let travel_local = inv_rot * travel;
        let mut best: Option<Impact> = None;

        for hull in hulls {
            for &ti in &broad.trunks {
                let cyl = self.world.trunks[ti];
                if let Some(hit) =
                    sweep_convex_vs_cylinder(hull, pose.position, pose.rotation, travel, cyl)
                    && best.as_ref().is_none_or(|b| hit.time < b.time)
                {
                    best = Some(Impact {
                        time: hit.time,
                        normal: hit.normal,
                        response_normal: hit.normal,
                        point: hit.point,
                    });
                }
            }
            for &fi in &broad.faces {
                let obstacle = &self.world.faces[fi];
                if !car_bounds.intersects(obstacle.bounds) {
                    continue;
                }
                let transformed;
                let fixed = if let Some(anchor) = obstacle.billboard_anchor {
                    transformed = Triangle::new(
                        obstacle
                            .triangle
                            .vertices
                            .map(|offset| anchor + self.billboard.transform(offset)),
                    );
                    let Some(triangle) = &transformed else {
                        continue;
                    };
                    triangle
                } else {
                    &obstacle.triangle
                };
                let tri_local = fixed.vertices.map(|v| inv_rot * (v - pose.position));
                let tri_normal_local = (inv_rot * fixed.normal).normalize_or_zero();
                if tri_normal_local == Vec3::ZERO {
                    continue;
                }
                let Some(hit) =
                    sweep_convex_vs_triangle(hull, tri_local, tri_normal_local, travel_local)
                else {
                    continue;
                };
                let normal = (pose.rotation * hit.normal).normalize_or_zero();
                let point = pose.position + pose.rotation * hit.point;
                let mut response_normal = normal;
                if obstacle.kind == ObstacleKind::Fixed && obstacle.billboard_anchor.is_none() {
                    let toward_car = pose.position + travel * hit.time - point;
                    let sign = if fixed.normal.dot(toward_car).abs() > 1e-5 {
                        fixed.normal.dot(toward_car).signum()
                    } else {
                        -fixed.normal.dot(travel).signum()
                    };
                    let face_normal = fixed.normal * sign;
                    if normal.dot(face_normal) < 0.95
                        && !(face_normal.y.abs() < 0.45 && normal.y > 0.5)
                        && self.has_smooth_neighbor(fi, fixed, point)
                    {
                        response_normal = face_normal;
                    }
                }
                if best.as_ref().is_none_or(|b| hit.time < b.time) {
                    best = Some(Impact {
                        time: hit.time,
                        normal,
                        response_normal,
                        point,
                    });
                }
            }
        }
        best
    }

    fn has_smooth_neighbor(&self, hit_index: usize, fixed: &Triangle, point: Vec3) -> bool {
        const SEAM_MARGIN: f32 = 0.06;
        let query = Bounds {
            min: point - Vec3::splat(SEAM_MARGIN),
            max: point + Vec3::splat(SEAM_MARGIN),
        };
        for current_cell in query.cells() {
            let Some(indices) = self.world.cells.get(&current_cell) else {
                continue;
            };
            for &other_index in indices {
                if other_index == hit_index {
                    continue;
                }
                let other = &self.world.faces[other_index];
                if other.kind != ObstacleKind::Fixed
                    || other.billboard_anchor.is_some()
                    || other.trunk_center.is_some()
                    || !query.intersects(other.bounds)
                {
                    continue;
                }
                if other.triangle.normal.dot(fixed.normal).abs() <= 0.65 {
                    continue;
                }
                let closest = closest_point_on_triangle(point, other.triangle.vertices);
                if closest.distance_squared(point) <= SEAM_MARGIN * SEAM_MARGIN {
                    return true;
                }
            }
        }
        false
    }

    pub fn overlaps_broadphase(
        self,
        car: &CarCollider,
        pose: CarPose,
        broadphase: &SceneryBroadphase,
    ) -> bool {
        let hulls = car.rigid_hulls();
        if hulls.is_empty() || (broadphase.trunks.is_empty() && broadphase.faces.is_empty()) {
            return false;
        }
        let inv_rot = pose.rotation.conjugate();
        let mut trunk_contacts = Vec::with_capacity(2);
        for hull in hulls {
            let (hull_min, hull_max) = hull.world_bounds(pose.position, pose.rotation);
            let hull_bounds = Bounds {
                min: hull_min,
                max: hull_max,
            };
            for &ti in &broadphase.trunks {
                let cyl = self.world.trunks[ti];
                let tb = Bounds {
                    min: vec3(cyl.base.x - cyl.radius, cyl.base.y, cyl.base.z - cyl.radius),
                    max: vec3(cyl.base.x + cyl.radius, cyl.top_y, cyl.base.z + cyl.radius),
                };
                if !hull_bounds.intersects(tb) {
                    continue;
                }
                trunk_contacts.clear();
                convex_vs_cylinder_contacts(
                    hull,
                    pose.position,
                    pose.rotation,
                    cyl,
                    &mut trunk_contacts,
                );
                if trunk_contacts.iter().any(|c| c.depth > 1e-4) {
                    return true;
                }
            }
            for &fi in &broadphase.faces {
                let obstacle = &self.world.faces[fi];
                if !hull_bounds.intersects(obstacle.bounds) {
                    continue;
                }
                let transformed;
                let fixed = if let Some(anchor) = obstacle.billboard_anchor {
                    transformed = Triangle::new(
                        obstacle
                            .triangle
                            .vertices
                            .map(|offset| anchor + self.billboard.transform(offset)),
                    );
                    let Some(triangle) = &transformed else {
                        continue;
                    };
                    triangle
                } else {
                    &obstacle.triangle
                };
                let tri_local = fixed.vertices.map(|v| inv_rot * (v - pose.position));
                let tri_normal_local = (inv_rot * fixed.normal).normalize_or_zero();
                if tri_normal_local == Vec3::ZERO {
                    continue;
                }
                if let Some(sat) = convex_vs_triangle_sat(hull, tri_local, tri_normal_local)
                    && sat.depth > 1e-4
                {
                    return true;
                }
            }
        }
        false
    }

    pub fn overlaps(self, car: &CarCollider, pose: CarPose) -> bool {
        let hulls = car.rigid_hulls();
        if hulls.is_empty() {
            return false;
        }
        let radius = Vec3::splat(car.hull_radius() + 0.02);
        let car_bounds = Bounds {
            min: pose.position - radius,
            max: pose.position + radius,
        };
        let inv_rot = pose.rotation.conjugate();
        let mut trunk_contacts = Vec::with_capacity(2);
        for current_cell in car_bounds.cells() {
            if let Some(t_indices) = self.world.trunk_cells.get(&current_cell) {
                for &ti in t_indices {
                    let cyl = self.world.trunks[ti];
                    let tb = Bounds {
                        min: vec3(cyl.base.x - cyl.radius, cyl.base.y, cyl.base.z - cyl.radius),
                        max: vec3(cyl.base.x + cyl.radius, cyl.top_y, cyl.base.z + cyl.radius),
                    };
                    if !car_bounds.intersects(tb) {
                        continue;
                    }
                    for hull in hulls {
                        trunk_contacts.clear();
                        convex_vs_cylinder_contacts(
                            hull,
                            pose.position,
                            pose.rotation,
                            cyl,
                            &mut trunk_contacts,
                        );
                        if trunk_contacts.iter().any(|c| c.depth > 1e-4) {
                            return true;
                        }
                    }
                }
            }
            if let Some(indices) = self.world.cells.get(&current_cell) {
                for &index in indices {
                    let obstacle = &self.world.faces[index];
                    if !car_bounds.intersects(obstacle.bounds) {
                        continue;
                    }
                    let transformed;
                    let fixed = if let Some(anchor) = obstacle.billboard_anchor {
                        transformed = Triangle::new(
                            obstacle
                                .triangle
                                .vertices
                                .map(|offset| anchor + self.billboard.transform(offset)),
                        );
                        let Some(triangle) = &transformed else {
                            continue;
                        };
                        triangle
                    } else {
                        &obstacle.triangle
                    };
                    let tri_local = fixed.vertices.map(|v| inv_rot * (v - pose.position));
                    let tri_normal_local = (inv_rot * fixed.normal).normalize_or_zero();
                    if tri_normal_local == Vec3::ZERO {
                        continue;
                    }
                    for hull in hulls {
                        if let Some(sat) =
                            convex_vs_triangle_sat(hull, tri_local, tri_normal_local)
                            && sat.depth > 1e-4
                        {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }

    #[cfg(test)]
    pub fn overlap_contact(self, car: &CarCollider, pose: CarPose) -> Option<(Vec3, Vec3)> {
        let radius = Vec3::splat(car.hull_radius() + 0.05);
        let mut broad = SceneryBroadphase::default();
        self.query_broadphase(pose.position - radius, pose.position + radius, &mut broad);
        let mut contacts = Vec::new();
        self.collect_contacts(car, pose, &broad, &mut contacts);
        contacts.first().map(|c| (c.point, c.normal))
    }

    /// Tests an oriented bounding box (8 world-space corners) of an open/loose/detached
    /// car panel against fixed scenery obstacles (trees, poles, walls, fences).
    pub fn panel_box_hit(self, corners: &[Vec3; 8], sweep: Vec3) -> Option<PanelObstacleHit> {
        const BOX_TRIS: [[usize; 3]; 12] = [
            [0, 2, 1], [0, 3, 2], // min-z face
            [4, 5, 6], [4, 6, 7], // max-z face
            [0, 1, 5], [0, 5, 4], // min-y face
            [3, 7, 6], [3, 6, 2], // max-y face
            [0, 4, 7], [0, 7, 3], // min-x face
            [1, 2, 6], [1, 6, 5], // max-x face
        ];
        let mut box_bounds = Bounds::EMPTY;
        for &c in corners {
            box_bounds = box_bounds.merge(Bounds { min: c, max: c });
        }
        let swept_bounds = box_bounds.swept(sweep);
        let mut tris = Vec::with_capacity(12);
        for [a, b, c] in BOX_TRIS {
            if let Some(tri) = Triangle::new([corners[a], corners[b], corners[c]]) {
                tris.push(tri);
            }
        }
        if tris.is_empty() {
            return None;
        }
        let mut best: Option<PanelObstacleHit> = None;
        for current_cell in swept_bounds.cells() {
            if let Some(t_indices) = self.world.trunk_cells.get(&current_cell) {
                for &ti in t_indices {
                    let cyl = self.world.trunks[ti];
                    let tb = Bounds {
                        min: vec3(cyl.base.x - cyl.radius, cyl.base.y, cyl.base.z - cyl.radius),
                        max: vec3(cyl.base.x + cyl.radius, cyl.top_y, cyl.base.z + cyl.radius),
                    };
                    if !swept_bounds.intersects(tb) {
                        continue;
                    }
                    if let Some(hit) = obb_corners_vs_cylinder_sweep(corners, sweep, cyl)
                        && best.as_ref().is_none_or(|old| hit.time < old.time)
                    {
                        best = Some(PanelObstacleHit {
                            point: hit.point,
                            normal: hit.normal,
                            time: hit.time,
                        });
                    }
                }
            }
            let Some(indices) = self.world.cells.get(&current_cell) else {
                continue;
            };
            for &index in indices {
                let obstacle = &self.world.faces[index];
                if !swept_bounds.intersects(obstacle.bounds)
                    || cell(swept_bounds.min.max(obstacle.bounds.min)) != current_cell
                {
                    continue;
                }
                let transformed;
                let fixed = if let Some(anchor) = obstacle.billboard_anchor {
                    transformed = Triangle::new(
                        obstacle
                            .triangle
                            .vertices
                            .map(|offset| anchor + self.billboard.transform(offset)),
                    );
                    let Some(triangle) = &transformed else {
                        continue;
                    };
                    triangle
                } else {
                    &obstacle.triangle
                };
                for moving in &tris {
                    if !moving.bounds.swept(sweep).intersects(fixed.bounds) {
                        continue;
                    }
                    let Some(mut impact) = sweep_triangle(moving, fixed, sweep) else {
                        continue;
                    };
                    if sweep != Vec3::ZERO && impact.time < 0.0 && obstacle.kind == ObstacleKind::Fixed {
                        // Still report genuine overlap if box is already penetrating an obstacle
                        if impact.time < -0.5 {
                            continue;
                        }
                    }
                    impact.time = impact.time.max(0.0);
                    let point = contact_point(*moving, *fixed, sweep * impact.time);
                    let normal = obstacle
                        .trunk_center
                        .and_then(|center| (point.xz() - center).try_normalize())
                        .map_or(impact.normal, |radial| vec3(radial.x, 0.0, radial.y));
                    if best.as_ref().is_none_or(|old| impact.time < old.time) {
                        best = Some(PanelObstacleHit {
                            point,
                            normal,
                            time: impact.time,
                        });
                    }
                }
            }
        }
        best
    }

    fn contacts(
        self,
        car: &CarCollider,
        pose: CarPose,
        travel: Vec3,
        cells: &HashMap<IVec2, Vec<usize>>,
        prop_geometry: Option<&dyn Fn(usize) -> PropGeometry>,
    ) -> Option<TriangleContact> {
        if car.faces.is_empty() {
            return None;
        }
        let wheel_travel = pose
            .wheels
            .iter()
            .map(|wheel| wheel.offset.length())
            .fold(0.0, f32::max);
        let radius = Vec3::splat(car.radius + wheel_travel);
        let car_bounds = Bounds {
            min: pose.position - radius,
            max: pose.position + radius,
        }
        .swept(travel);
        let mut scratch = car.scratch.borrow_mut();
        let mut swept_car_ready = false;
        let root = car.nodes.len() - 1;
        let mut first = None;
        for current_cell in car_bounds.cells() {
            let Some(indices) = cells.get(&current_cell) else {
                continue;
            };
            for &index in indices {
                let obstacle = &self.world.faces[index];
                let prop = match obstacle.kind {
                    ObstacleKind::Prop(id) | ObstacleKind::Pole(id, _) => Some(id),
                    _ => None,
                };
                if !car_bounds.intersects(obstacle.bounds)
                    || cell(car_bounds.min.max(obstacle.bounds.min)) != current_cell
                {
                    continue;
                }
                if !swept_car_ready {
                    scratch.refit(car, pose, travel);
                    swept_car_ready = true;
                }
                let swept_car = SweptCar {
                    nodes: &car.nodes,
                    bounds: &scratch.bounds,
                    faces: &scratch.faces,
                };
                if !swept_car.bounds[root].intersects(obstacle.bounds) {
                    continue;
                }
                let placement = prop
                    .zip(prop_geometry)
                    .map_or(PropGeometry::Fixed, |(id, place)| place(id));
                let transformed;
                let fixed = match (placement, obstacle.billboard_anchor) {
                    (PropGeometry::Disabled, _) => continue,
                    (PropGeometry::Moved(pose), _) => {
                        transformed = Triangle::new(
                            obstacle
                                .triangle
                                .vertices
                                .map(|v| pose.position + pose.axes * (v - pose.origin)),
                        );
                        let Some(triangle) = &transformed else {
                            continue;
                        };
                        triangle
                    }
                    (_, Some(anchor)) => {
                        transformed = Triangle::new(
                            obstacle
                                .triangle
                                .vertices
                                .map(|offset| anchor + self.billboard.transform(offset)),
                        );
                        let Some(triangle) = &transformed else {
                            continue;
                        };
                        triangle
                    }
                    _ => &obstacle.triangle,
                };
                let mut obstacle_hit = None;
                let overlapping = swept_car.any_face(root, fixed.bounds, &mut |moving, order| {
                    let Some(mut impact) = sweep_triangle(moving, fixed, travel) else {
                        return false;
                    };
                    if travel == Vec3::ZERO {
                        obstacle_hit = Some((impact, order, *moving));
                        return true;
                    }
                    if impact.time < 0.0 && obstacle.kind == ObstacleKind::Fixed {
                        return false;
                    }
                    impact.time = impact.time.max(0.0);
                    // For an edge of a thin object, use the fixed surface normal
                    // when it faces the contact. This keeps glancing hits sliding
                    // along the obstacle instead of catching on its triangulation.
                    let face_normal = fixed.normal * -fixed.normal.dot(travel).signum();
                    if face_normal.dot(impact.normal) > 0.5 && face_normal.dot(travel) < -1e-7 {
                        impact.normal = face_normal;
                    }
                    if obstacle_hit.is_none_or(|(hit, face, _): (Sweep, usize, Triangle)| {
                        impact.time < hit.time || (impact.time == hit.time && order < face)
                    }) {
                        obstacle_hit = Some((impact, order, *moving));
                    }
                    false
                });
                if let Some((impact, _, moving)) = obstacle_hit {
                    let contact = TriangleContact {
                        sweep: impact,
                        moving,
                        fixed: *fixed,
                        prop,
                    };
                    if overlapping {
                        return Some(contact);
                    }
                    if first
                        .as_ref()
                        .is_none_or(|hit: &TriangleContact| impact.time < hit.sweep.time)
                    {
                        first = Some(contact);
                    }
                }
            }
        }
        first
    }
}

pub(super) struct SceneryParticleMotion<'a> {
    nearby: NearbyObstacles<'a>,
    moving: BTreeMap<usize, (bool, ParticleMotion)>,
    tree: &'a SceneryParticleTree,
}

struct SceneryParticleTree {
    faces: Vec<usize>,
    nodes: Vec<CarNode>,
    bounds: Vec<Bounds>,
}

impl SceneryParticleTree {
    fn new(faces: &[ObstacleFace]) -> Self {
        let mut indices: Vec<_> = (0..faces.len()).collect();
        let mut nodes = Vec::new();
        build_tree(&mut indices, 0, &mut nodes, &|&index| {
            let bounds = faces[index].particle_bounds();
            (bounds.min + bounds.max) * 0.5
        });
        let mut bounds: Vec<Bounds> = Vec::with_capacity(nodes.len());
        for node in &nodes {
            bounds.push(match node {
                CarNode::Leaf(range) => indices[range.clone()]
                    .iter()
                    .fold(Bounds::EMPTY, |bounds, &index| {
                        bounds.merge(faces[index].particle_bounds())
                    }),
                CarNode::Branch(a, b) => bounds[*a].merge(bounds[*b]),
            });
        }
        Self {
            faces: indices,
            nodes,
            bounds,
        }
    }

    fn visit(&self, node: usize, bounds: Bounds, visit: &mut impl FnMut(usize)) {
        if !self.bounds[node].intersects(bounds) {
            return;
        }
        match &self.nodes[node] {
            CarNode::Leaf(range) => self.faces[range.clone()].iter().copied().for_each(visit),
            CarNode::Branch(a, b) => {
                self.visit(*a, bounds, visit);
                self.visit(*b, bounds, visit);
            }
        }
    }
}

impl SceneryParticleMotion<'_> {
    fn moves(&self, kind: ObstacleKind) -> bool {
        match kind {
            ObstacleKind::Prop(id) => self.moving.contains_key(&id),
            ObstacleKind::Pole(id, stump) => self
                .moving
                .get(&id)
                .is_some_and(|(detached, _)| !stump || !detached),
            _ => false,
        }
    }

    pub fn cast(&self, from: Vec3, to: Vec3) -> Option<ParticleHit> {
        let world = self.nearby.world;
        let bounds = Bounds::segment(from, to);
        let mut first = None;
        self.tree
            .visit(self.tree.nodes.len() - 1, bounds, &mut |index| {
                let face = &world.faces[index];
                if !bounds.intersects(face.particle_bounds()) || self.moves(face.kind) {
                    return;
                }
                let hit = if let Some(anchor) = face.billboard_anchor {
                    ParticleHit::triangle(
                        face.triangle
                            .vertices
                            .map(|offset| anchor + self.nearby.billboard.transform(offset)),
                        from,
                        to,
                    )
                } else {
                    face.triangle.particle_hit(from, to)
                };
                ParticleHit::keep_first(&mut first, hit);
            });
        // Moving props are checked in their rest frame, including after they leave their grid cells.
        for (id, (detached, motion)) in &self.moving {
            let Some((rest_bounds, faces)) = world.movable_faces.get(id) else {
                continue;
            };
            let (start, end) = motion.segment(from, to);
            if !rest_bounds.intersects(Bounds::segment(start, end)) {
                continue;
            }
            let mut local = None;
            for &index in faces {
                let face = &world.faces[index];
                if *detached && matches!(face.kind, ObstacleKind::Pole(_, true)) {
                    continue;
                }
                ParticleHit::keep_first(&mut local, face.triangle.particle_hit(start, end));
            }
            ParticleHit::keep_first(&mut first, local.map(|hit| motion.to_world(hit, from, to)));
        }
        first
    }
}

fn contact_point(mut moving: Triangle, mut fixed: Triangle, travel: Vec3) -> Vec3 {
    // Work in a shared local frame to keep the contact precise far from the origin.
    let origin = fixed.vertices[0];
    moving.vertices = moving.vertices.map(|v| v - origin + travel);
    fixed.vertices = fixed.vertices.map(|v| v - origin);
    let mut points = Vec3::ZERO;
    let mut count = 0;
    let mut min_gap = f32::INFINITY;
    let mut consider = |a: Vec3, b: Vec3| {
        const GAP_TOLERANCE_SQUARED: f32 = 1.0e-8;
        let gap = a.distance_squared(b);
        if gap + GAP_TOLERANCE_SQUARED < min_gap {
            points = Vec3::ZERO;
            count = 0;
        }
        min_gap = min_gap.min(gap);
        if gap <= min_gap + GAP_TOLERANCE_SQUARED {
            points += (a + b) * 0.5;
            count += 1;
        }
    };
    // The first touch is vertex/face or edge/edge. Keep the closest feature
    // pair in case rounding leaves a small gap at the swept time of impact.
    for (from, to) in [(moving, fixed), (fixed, moving)] {
        for point in from.vertices {
            let projected = point - to.normal * (point - to.vertices[0]).dot(to.normal);
            if to.contains(projected) {
                consider(point, projected);
            }
            for (&edge, start) in to.edges.iter().zip(to.vertices) {
                let along = ((point - start).dot(edge) / edge.length_squared()).clamp(0.0, 1.0);
                consider(point, start + along * edge);
            }
        }
    }
    for (&a, p) in moving.edges.iter().zip(moving.vertices) {
        for (&b, q) in fixed.edges.iter().zip(fixed.vertices) {
            let axis = a.cross(b);
            let denom = axis.length_squared();
            if denom > AXIS_EPSILON {
                let delta = q - p;
                let s = delta.cross(b).dot(axis) / denom;
                let t = delta.cross(a).dot(axis) / denom;
                if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
                    consider(p + s * a, q + t * b);
                }
            }
        }
    }
    origin + points / count as f32
}

fn sweep_triangle(moving: &Triangle, fixed: &Triangle, travel: Vec3) -> Option<Sweep> {
    let mut entry = f32::NEG_INFINITY;
    let mut exit = 1.0_f32;
    let mut normal = Vec3::ZERO;
    let limit = |axis: Vec3, entry: &mut f32, exit: &mut f32, normal: &mut Vec3| {
        if axis.length_squared() <= AXIS_EPSILON {
            return true;
        }
        let axis = axis.normalize();
        // Work relative to a shared origin to keep projection precision far from (0,0,0).
        let origin = fixed.vertices[0];
        let [a, b, c] = moving.vertices.map(|vertex| axis.dot(vertex - origin));
        let [_, q, r] = fixed.vertices.map(|vertex| axis.dot(vertex - origin));
        let near = 0.0_f32.min(q).min(r) - a.max(b).max(c);
        let far = 0.0_f32.max(q).max(r) - a.min(b).min(c);
        let speed = axis.dot(travel);
        if speed.abs() < 1e-8 {
            return near <= 1e-6 && far >= -1e-6;
        }
        let t0 = near / speed;
        let t1 = far / speed;
        let enter = t0.min(t1);
        if enter > *entry {
            *entry = enter;
            *normal = -axis * speed.signum();
        }
        *exit = exit.min(t0.max(t1));
        *entry <= *exit + 1e-6 && *exit >= 0.0
    };
    // Face normals and edge cross products are separating axes for two triangles.
    let axes = [fixed.normal, moving.normal].into_iter().chain(
        moving
            .edges
            .into_iter()
            .flat_map(|edge| fixed.edges.map(|other| edge.cross(other))),
    );
    for axis in axes {
        if !limit(axis, &mut entry, &mut exit, &mut normal) {
            return None;
        }
    }
    // Coplanar triangles also need separating axes within their common plane.
    if moving.normal.cross(fixed.normal).length_squared() < 1e-8 {
        for edge in moving.edges.into_iter().chain(fixed.edges) {
            if !limit(fixed.normal.cross(edge), &mut entry, &mut exit, &mut normal) {
                return None;
            }
        }
    }
    Some(Sweep {
        time: entry,
        normal,
    })
}

fn closest_point_on_triangle(point: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = point - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = point - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    let cp = point - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

#[cfg(test)]
impl CarCollider {
    pub fn single(faces: Vec<[Vec3; 3]>) -> Self {
        Self::new([(
            PartMount {
                wheel: None,
                pivot: Vec3::ZERO,
                panel: None,
            },
            faces,
        )])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distant_pole_triangles_do_not_enter_particle_queries_through_the_bending_margin() {
        let mut obstacles = Obstacles::default();
        for i in 0..32 {
            let top = Vec3::Y * (35.0 + i as f32 * 0.01);
            obstacles.insert_pole(0, [top, top + Vec3::X, top + Vec3::Z], Vec3::ZERO, false);
        }
        let bounds = Bounds::segment(vec3(2.0, 34.9, 0.2), vec3(2.1, 35.1, 0.3));
        assert!(obstacles.faces[0].bounds.intersects(bounds));
        let tree = obstacles.particle_tree();
        let mut visited = 0;
        tree.visit(tree.nodes.len() - 1, bounds, &mut |_| visited += 1);
        assert_eq!(visited, 0);
    }

    #[test]
    fn particle_cast_accounts_for_the_motion_of_a_wheel() {
        let triangle = [Vec3::ZERO, Vec3::Y, Vec3::Z];
        let car = CarCollider::new([(
            PartMount {
                wheel: Some(0),
                pivot: Vec3::ZERO,
                panel: None,
            },
            vec![triangle],
        )]);
        let wheel = WheelPose {
            offset: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let before = CarPose {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            wheels: [wheel; 4],
        };
        let mut after = before;
        after.wheels[0].offset.x = 0.2;
        let point = vec3(0.12, 0.25, 0.25);
        let hit = car
            .particle_motion(before, after)
            .cast(point, point)
            .unwrap();
        assert!((hit.time - 0.6).abs() < 1e-5);
        assert_eq!(hit.normal, Vec3::X);
        assert!((hit.surface_velocity.x - 0.2 / STEP).abs() < 1e-5);
        assert!(
            car.particle_motion(before, before)
                .cast(point, point)
                .is_none()
        );
    }

    #[test]
    fn a_detached_pole_has_particles_hit_its_moved_stem_and_its_original_stump() {
        let mut obstacles = Obstacles::default();
        let stem = [Vec3::Y, Vec3::Y * 2.0, Vec3::Y + Vec3::Z];
        let stump = [Vec3::ZERO, Vec3::Y, Vec3::Z];
        obstacles.insert_pole(0, stem, Vec3::ZERO, false);
        obstacles.insert_pole(0, stump, Vec3::ZERO, true);
        let position = Vec3::X * 21.0;
        let mut scenery = obstacles
            .at(BillboardBasis::new(Vec3::Z))
            .particle_motion(&[]);
        scenery.moving.insert(
            0,
            (
                true,
                ParticleMotion {
                    before: ParticleFrame::new(position, Mat3::IDENTITY),
                    after: ParticleFrame::new(position, Mat3::IDENTITY),
                },
            ),
        );
        let start = vec3(-0.5, 1.25, 0.25);
        let end = start + Vec3::X;
        assert!(scenery.cast(start, end).is_none());
        assert!(scenery.cast(start + position, end + position).is_some());
        assert!(scenery.cast(start - Vec3::Y, end - Vec3::Y).is_some());
    }

    #[test]
    fn sweeps_across_thin_faces_even_when_the_end_pose_is_clear() {
        let mut obstacles = Obstacles::default();
        obstacles.insert(
            [
                vec3(-2.0, -1.0, 3.0),
                vec3(2.0, -1.0, 3.0),
                vec3(0.0, 2.0, 3.0),
            ],
            None,
        );
        let obstacles = obstacles.at(BillboardBasis::new(Vec3::Z));
        let car = CarCollider::single(vec![[
            vec3(-0.5, -0.5, 0.5),
            vec3(0.5, -0.5, 0.5),
            vec3(0.0, 0.5, 0.5),
        ]]);
        let pose = CarPose {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        let travel = Vec3::Z * 10.0;
        assert!(!obstacles.overlaps(
            &car,
            CarPose {
                position: travel,
                ..pose
            }
        ));
        let impact = obstacles.cast(&car, pose, travel).unwrap();
        assert_eq!(impact.time, 0.25);
        assert_eq!(impact.normal, -Vec3::Z);
    }

    #[test]
    fn a_coplanar_gap_stays_open_inside_the_triangle_bounds() {
        let a = Triangle::new([Vec3::ZERO, Vec3::X, Vec3::Y]).unwrap();
        let b = Triangle::new([
            vec3(0.6, 0.6, 0.0),
            vec3(1.0, 0.6, 0.0),
            vec3(0.6, 1.0, 0.0),
        ])
        .unwrap();
        assert!(a.bounds.intersects(b.bounds));
        assert!(sweep_triangle(&a, &b, Vec3::ZERO).is_none());
    }

    #[test]
    fn solid_convex_hull_blocks_trunk_inside_body_and_passes_outside() {
        let car = CarCollider::single(vec![
            [
                vec3(-1.0, 0.0, 1.0),
                vec3(-1.0, 0.0, -1.0),
                vec3(-1.0, 1.0, 0.0),
            ],
            [
                vec3(1.0, 0.0, -1.0),
                vec3(1.0, 0.0, 1.0),
                vec3(1.0, 1.0, 0.0),
            ],
        ]);
        let mut world = Obstacles::default();
        world.insert_trunk(vec3(0.0, 0.0, 5.0), 3.0, 0.2);
        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        let pose = CarPose {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        // Solid volume catches a trunk along the centerline instead of letting it pass through.
        assert!(obstacles.cast(&car, pose, Vec3::Z * 10.0).is_some());
        // Outside the car's half-width (1.0 m) + trunk radius (0.2 m) it clears cleanly.
        let cleared = CarPose {
            position: Vec3::X * 1.3,
            ..pose
        };
        assert!(obstacles.cast(&car, cleared, Vec3::Z * 10.0).is_none());
    }

    #[test]
    fn mirror_panel_moves_for_particles_while_rigid_hull_excludes_mirrors() {
        let body_tri = [
            vec3(-0.80, 0.0, -1.5),
            vec3(0.80, 0.0, -1.5),
            vec3(0.0, 0.8, 1.5),
        ];
        let mirror_tri = [
            vec3(0.95, 0.5, 0.5),
            vec3(0.95, 0.5, 0.3),
            vec3(0.95, 0.7, 0.4),
        ];
        let mut car = CarCollider::new([
            (
                PartMount {
                    wheel: None,
                    pivot: Vec3::ZERO,
                    panel: None,
                },
                vec![body_tri],
            ),
            (
                PartMount {
                    wheel: None,
                    pivot: Vec3::ZERO,
                    panel: Some(PanelId::MirrorL.index()),
                },
                vec![mirror_tri],
            ),
        ]);
        // Rigid chassis hull excludes MirrorL so the body half-width stays 0.80 m.
        let (_, max_b) = car.hull_local_bounds();
        assert!((max_b.x - 0.80).abs() < 1e-4, "mirror inflated hull width: {}", max_b.x);

        let pose = CarPose {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        // Particle motion hits the attached mirror.
        assert!(
            car.particle_motion(pose, pose)
                .cast(vec3(0.5, 0.55, 0.4), vec3(1.5, 0.55, 0.4))
                .is_some()
        );
        // Detached mirror (None) disappears from particle motion while rigid hull stays intact.
        let mut transforms = [Some(Mat4::IDENTITY); PANEL_COUNT];
        transforms[PanelId::MirrorL.index()] = None;
        car.set_panel_transforms(transforms);
        assert!(
            car.particle_motion(pose, pose)
                .cast(vec3(0.5, 0.55, 0.4), vec3(1.5, 0.55, 0.4))
                .is_none()
        );
        assert!(!car.rigid_hulls().is_empty());
    }

    #[test]
    fn smooth_panel_seam_uses_face_normal_instead_of_edge_snag() {
        // Two adjacent vertical fence panels in the XY/XZ plane meeting at x = 0,
        // with the second panel bending slightly (~3 deg) inward toward -Z.
        let mut world = Obstacles::default();
        let a0 = vec3(-5.0, 0.0, 0.0);
        let a1 = vec3(0.0, 0.0, 0.0);
        let a2 = vec3(0.0, 2.0, 0.0);
        let a3 = vec3(-5.0, 2.0, 0.0);
        world.insert([a0, a1, a2], None);
        world.insert([a0, a2, a3], None);
        let b1 = vec3(5.0, 0.0, -0.25);
        let b2 = vec3(5.0, 2.0, -0.25);
        world.insert([a1, b1, b2], None);
        world.insert([a1, b2, a2], None);

        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        // Thin car front-left bumper triangle straddling z = 0 slightly while moving along +X.
        let car = CarCollider::single(vec![[
            vec3(-0.2, 0.0, 0.95),
            vec3(-0.2, 0.0, 1.01),
            vec3(-0.2, 0.5, 1.01),
        ]]);
        let pose = CarPose {
            position: vec3(0.0, 0.5, -1.0),
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        let hit = obstacles
            .cast(&car, pose, vec3(0.5, 0.0, 0.0))
            .expect("contact attendu sur la couture");
        assert!(
            hit.response_normal.z < -0.9,
            "la normale de réaction doit repousser latéralement (-Z), pas accrocher en frontal : {:?}",
            hit.response_normal
        );
    }

    #[test]
    fn exposed_panel_end_preserves_head_on_normal() {
        // Single vertical panel with an exposed free end at x = 0 (no neighbor).
        let mut world = Obstacles::default();
        let b0 = vec3(0.0, 0.0, 0.0);
        let b1 = vec3(5.0, 0.0, 0.0);
        let b2 = vec3(5.0, 2.0, 0.0);
        let b3 = vec3(0.0, 2.0, 0.0);
        world.insert([b0, b1, b2], None);
        world.insert([b0, b2, b3], None);

        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        let car = CarCollider::single(vec![[
            vec3(-0.2, 0.0, 0.95),
            vec3(-0.2, 0.0, 1.05),
            vec3(-0.2, 0.5, 1.05),
        ]]);
        let pose = CarPose {
            position: vec3(0.0, 0.5, -1.0),
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        let hit = obstacles
            .cast(&car, pose, vec3(0.5, 0.0, 0.0))
            .expect("contact attendu sur l'extrémité libre");
        assert!(
            hit.response_normal.x < -0.9,
            "une extrémité libre doit conserver sa normale frontale (-X) : {:?}",
            hit.response_normal
        );
    }

    #[test]
    fn cast_against_guardrail_top_edge_seam_preserves_upward_response_normal() {
        let mut world = Obstacles::default();
        // Two adjacent vertical guardrail quads at x = 0, y in [0, 0.75], meeting at z = 0.
        for (z0, z1) in [(-4.0_f32, 0.0_f32), (0.0_f32, 4.0_f32)] {
            let a = vec3(0.0, 0.0, z0);
            let b = vec3(0.0, 0.0, z1);
            let c = vec3(0.0, 0.75, z1);
            let d = vec3(0.0, 0.75, z0);
            world.insert([a, b, c], None);
            world.insert([a, c, d], None);
        }
        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        let car = CarCollider::single(vec![[
            vec3(-0.85, -0.35, -0.8),
            vec3(0.85, -0.35, -0.8),
            vec3(0.0, -0.35, 0.8),
        ]]);
        let pose = CarPose {
            position: vec3(0.0, 1.12, 0.0),
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        let hit = obstacles
            .cast(&car, pose, vec3(0.0, -0.05, 0.0))
            .expect("contact attendu sur le haut de la glissière");
        assert!(
            hit.response_normal.y > 0.7,
            "la normale de réaction sur le haut de la glissière doit rester verticale (+Y) : {:?}",
            hit.response_normal
        );
    }

    #[test]
    fn overlap_contact_on_guardrail_top_returns_upward_normal() {
        let mut world = Obstacles::default();
        world.insert(
            [
                vec3(0.0, 0.0, -2.0),
                vec3(0.0, 0.0, 2.0),
                vec3(0.0, 0.75, 2.0),
            ],
            None,
        );
        world.insert(
            [
                vec3(0.0, 0.0, -2.0),
                vec3(0.0, 0.75, 2.0),
                vec3(0.0, 0.75, -2.0),
            ],
            None,
        );
        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        // Horizontal belly triangle overlapping guardrail top (y = 0.75) by 2 cm (at y = 0.73).
        let car = CarCollider::single(vec![[
            vec3(-0.85, -0.35, -0.8),
            vec3(0.85, -0.35, -0.8),
            vec3(0.0, -0.35, 0.8),
        ]]);
        let pose = CarPose {
            position: vec3(0.0, 1.08, 0.0),
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        let (_, normal) = obstacles
            .overlap_contact(&car, pose)
            .expect("overlap attendu sur le haut de la glissière");
        assert!(
            normal.y > 0.7,
            "overlap_contact sur le haut d'une glissière doit renvoyer +Y : {normal:?}"
        );
    }

    #[test]
    fn overlap_contact_on_wall_side_keeps_horizontal_face_normal() {
        let mut world = Obstacles::default();
        world.insert(
            [
                vec3(0.84, -1.0, -4.0),
                vec3(0.84, -1.0, 4.0),
                vec3(0.84, 3.0, 4.0),
            ],
            None,
        );
        world.insert(
            [
                vec3(0.84, -1.0, -4.0),
                vec3(0.84, 3.0, 4.0),
                vec3(0.84, 3.0, -4.0),
            ],
            None,
        );
        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        // Horizontal belly triangle overlapping vertical wall at x = 0.84 by 1 cm (x in [-0.85, 0.85]).
        let car = CarCollider::single(vec![[
            vec3(-0.85, -0.35, -1.0),
            vec3(0.85, -0.35, -1.0),
            vec3(0.85, -0.35, 1.0),
        ]]);
        let pose = CarPose {
            position: vec3(0.0, 0.5, 0.0),
            rotation: Quat::IDENTITY,
            wheels: [WheelPose::default(); 4],
        };
        let (_, normal) = obstacles
            .overlap_contact(&car, pose)
            .expect("overlap attendu sur le côté du mur");
        assert!(
            normal.x.abs() > 0.9,
            "overlap_contact sur un mur latéral doit rester horizontal : {normal:?}"
        );
    }
}
