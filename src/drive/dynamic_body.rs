use std::collections::HashMap;

use glam::*;

use super::{
    obstacles::{CarPose, NearbyObstacles},
    physics::Car,
    props::PropTransform,
    suspension::{Axles, GRAVITY},
    terrain::Terrain,
};

pub(super) const SPATIAL_CELL_SIZE: f32 = 8.0;
const AIR_DENSITY: f32 = 1.225;
const SLEEP_LINEAR_SQ: f32 = 0.04;
const SLEEP_ANGULAR_SQ: f32 = 0.09;
const SLEEP_DELAY_S: f32 = 0.40;
const OUT_OF_WORLD_DROP_M: f32 = 35.0;
const MIN_HALF_EXTENT_INERTIA_M: f32 = 0.06;
const TERRAIN_SLOP_M: f32 = 0.004;
const PAIR_COMPLIANT_SLOP_M: f32 = 0.03;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum BodyShape {
    Box { half_extents: Vec3 },
    /// Cylinder centered at the body origin with local symmetry axis `+Y`.
    Cylinder { radius: f32, half_height: f32 },
}

impl BodyShape {
    pub fn bounding_radius(self) -> f32 {
        match self {
            Self::Box { half_extents } => half_extents.length(),
            Self::Cylinder {
                radius,
                half_height,
            } => radius.hypot(half_height),
        }
    }

    pub fn obb_half_extents(self) -> Vec3 {
        match self {
            Self::Box { half_extents } => half_extents,
            Self::Cylinder {
                radius,
                half_height,
            } => vec3(radius, half_height, radius),
        }
    }

    pub fn vertical_extent(self, rotation: Quat) -> f32 {
        match self {
            Self::Box { half_extents: h } => {
                let m = Mat3::from_quat(rotation);
                m.x_axis.y.abs() * h.x + m.y_axis.y.abs() * h.y + m.z_axis.y.abs() * h.z
            }
            Self::Cylinder {
                radius,
                half_height,
            } => {
                let axis_y = (rotation * Vec3::Y).y.abs();
                let sin_t = (1.0 - axis_y * axis_y).max(0.0).sqrt();
                half_height * axis_y + radius * sin_t
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct CompliantSpec {
    pub max_compression_m: f32,
    pub stiffness_per_mass: f32,
    pub damping_ratio: f32,
    pub car_friction: f32,
    pub squash_visual: f32,
}

impl CompliantSpec {
    pub const STRAW: Self = Self {
        max_compression_m: 0.32,
        stiffness_per_mass: 260.0,
        damping_ratio: 0.95,
        car_friction: 0.22,
        squash_visual: 0.18,
    };

    pub const RUBBER: Self = Self {
        max_compression_m: 0.16,
        stiffness_per_mass: 850.0,
        damping_ratio: 0.55,
        car_friction: 0.42,
        squash_visual: 0.09,
    };
}

#[derive(Clone, Copy, Debug)]
pub(super) struct DynamicBody {
    pub rest_origin: Vec3,
    pub rest_rotation: Quat,
    pub position: Vec3,
    pub previous_position: Vec3,
    pub rotation: Quat,
    pub previous_rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub shape: BodyShape,
    pub mass_kg: f32,
    pub inv_mass: f32,
    pub inv_inertia_local: Vec3,
    pub friction: f32,
    pub restitution: f32,
    pub aero_area_cd: f32,
    pub compliant: Option<CompliantSpec>,
    pub sleeping: bool,
    pub sleep_timer: f32,
    pub hit_cooldown: f32,
    pub active_ever: bool,
    pub squash_dir: Vec3,
    pub squash_amount: f32,
    pub previous_squash: f32,
    pub squash_permanent: f32,
    pub bounding_radius: f32,
}

fn compute_inv_inertia(shape: BodyShape, mass_kg: f32) -> Vec3 {
    let m = mass_kg.max(0.2);
    match shape {
        BodyShape::Box { half_extents } => {
            let hx = half_extents.x.max(MIN_HALF_EXTENT_INERTIA_M);
            let hy = half_extents.y.max(MIN_HALF_EXTENT_INERTIA_M);
            let hz = half_extents.z.max(MIN_HALF_EXTENT_INERTIA_M);
            let ix = (m * (hy * hy + hz * hz) / 3.0).max(0.01);
            let iy = (m * (hx * hx + hz * hz) / 3.0).max(0.01);
            let iz = (m * (hx * hx + hy * hy) / 3.0).max(0.01);
            vec3(1.0 / ix, 1.0 / iy, 1.0 / iz)
        }
        BodyShape::Cylinder {
            radius,
            half_height,
        } => {
            let r = radius.max(MIN_HALF_EXTENT_INERTIA_M);
            let h = (half_height * 2.0).max(MIN_HALF_EXTENT_INERTIA_M * 2.0);
            let iy = (0.5 * m * r * r).max(0.01);
            let ixz = (m * (3.0 * r * r + h * h) / 12.0).max(0.01);
            vec3(1.0 / ixz, 1.0 / iy, 1.0 / ixz)
        }
    }
}

impl DynamicBody {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        rest_origin: Vec3,
        rest_rotation: Quat,
        shape: BodyShape,
        mass_kg: f32,
        friction: f32,
        restitution: f32,
        aero_area_cd: f32,
        compliant: Option<CompliantSpec>,
    ) -> Self {
        let rest_rotation = rest_rotation.normalize();
        let mass_kg = mass_kg.max(0.2);
        Self {
            rest_origin,
            rest_rotation,
            position: rest_origin,
            previous_position: rest_origin,
            rotation: rest_rotation,
            previous_rotation: rest_rotation,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            shape,
            mass_kg,
            inv_mass: 1.0 / mass_kg,
            inv_inertia_local: compute_inv_inertia(shape, mass_kg),
            friction: friction.clamp(0.05, 1.5),
            restitution: restitution.clamp(0.0, 0.95),
            aero_area_cd: aero_area_cd.max(0.0),
            compliant,
            sleeping: true,
            sleep_timer: SLEEP_DELAY_S,
            hit_cooldown: 0.0,
            active_ever: false,
            squash_dir: Vec3::Z,
            squash_amount: 0.0,
            previous_squash: 0.0,
            squash_permanent: 0.0,
            bounding_radius: shape.bounding_radius(),
        }
    }

    pub fn wake(&mut self) {
        self.sleeping = false;
        self.sleep_timer = 0.0;
        self.active_ever = true;
    }

    pub fn reset(&mut self) {
        self.position = self.rest_origin;
        self.previous_position = self.rest_origin;
        self.rotation = self.rest_rotation;
        self.previous_rotation = self.rest_rotation;
        self.velocity = Vec3::ZERO;
        self.angular_velocity = Vec3::ZERO;
        self.sleeping = true;
        self.sleep_timer = SLEEP_DELAY_S;
        self.hit_cooldown = 0.0;
        self.active_ever = false;
        self.squash_dir = Vec3::Z;
        self.squash_amount = 0.0;
        self.previous_squash = 0.0;
        self.squash_permanent = 0.0;
    }

    pub fn sync_previous(&mut self) {
        self.previous_position = self.position;
        self.previous_rotation = self.rotation;
        self.previous_squash = self.squash_amount;
    }

    pub fn interpolated_pose(&self, fraction: f32) -> (Vec3, Quat) {
        let f = fraction.clamp(0.0, 1.0);
        (
            self.previous_position.lerp(self.position, f),
            self.previous_rotation.slerp(self.rotation, f).normalize(),
        )
    }

    /// World-space transform for `SceneryBatch::update_prop_vertices` (vertices stored in rest world space).
    /// Returns `None` while `!active_ever` so untouched batches stay GPU-static.
    pub fn prop_transform(&self, fraction: f32) -> Option<PropTransform> {
        if !self.active_ever {
            return None;
        }
        let f = fraction.clamp(0.0, 1.0);
        let (pos, rot) = self.interpolated_pose(f);
        let delta_rot = (rot * self.rest_rotation.conjugate()).normalize();
        let mut axes = Mat3::from_quat(delta_rot);
        let s = (self.previous_squash + (self.squash_amount - self.previous_squash) * f)
            .clamp(0.0, 0.25);
        if s > 1e-4 {
            let d = self.squash_dir.try_normalize().unwrap_or(Vec3::Y);
            let bulge = 1.0 + 0.35 * s;
            let comp = 1.0 - s;
            // Volume-preserving anisotropic squash in world space around the body origin:
            // S = bulge * I + (comp - bulge) * (d ⊗ d)
            let k = comp - bulge;
            let squash = Mat3::from_cols(
                vec3(bulge + k * d.x * d.x, k * d.y * d.x, k * d.z * d.x),
                vec3(k * d.x * d.y, bulge + k * d.y * d.y, k * d.z * d.y),
                vec3(k * d.x * d.z, k * d.y * d.z, bulge + k * d.z * d.z),
            );
            axes = squash * axes;
        }
        Some(PropTransform {
            origin: self.rest_origin,
            position: pos,
            axes,
            detached: false,
        })
    }

    pub fn inv_inertia_world(&self, moment: Vec3) -> Vec3 {
        let local = self.rotation.conjugate() * moment;
        self.rotation * (local * self.inv_inertia_local)
    }

    pub fn inv_mass_at(&self, arm: Vec3, dir: Vec3) -> f32 {
        let moment = arm.cross(dir);
        self.inv_mass + moment.dot(self.inv_inertia_world(moment))
    }

    pub fn apply_impulse_at(&mut self, impulse: Vec3, world_point: Vec3) {
        if impulse.length_squared() <= 1e-12 {
            return;
        }
        let arm = world_point - self.position;
        self.velocity += impulse * self.inv_mass;
        self.angular_velocity += self.inv_inertia_world(arm.cross(impulse));
    }

    pub fn velocity_at(&self, world_point: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(world_point - self.position)
    }

    pub fn world_obb_corners(&self) -> [Vec3; 8] {
        let h = self.shape.obb_half_extents();
        let mut out = [Vec3::ZERO; 8];
        let mut idx = 0;
        for sz in [-1.0_f32, 1.0] {
            for sy in [-1.0_f32, 1.0] {
                for sx in [-1.0_f32, 1.0] {
                    out[idx] = self.position + self.rotation * vec3(sx * h.x, sy * h.y, sz * h.z);
                    idx += 1;
                }
            }
        }
        out
    }

    fn relax_squash(&mut self, dt: f32) {
        if self.squash_amount > self.squash_permanent + 1e-4 {
            let decay = (-dt / 0.22).exp();
            self.squash_amount =
                self.squash_permanent + (self.squash_amount - self.squash_permanent) * decay;
        } else {
            self.squash_amount = self.squash_permanent;
        }
    }

    pub fn record_squash(&mut self, world_normal: Vec3, pen_m: f32) {
        let Some(spec) = self.compliant else {
            return;
        };
        let ratio = (pen_m / spec.max_compression_m.max(0.05)).clamp(0.0, 1.0);
        let target = ratio * spec.squash_visual;
        if target >= self.squash_amount {
            self.squash_dir = world_normal.try_normalize().unwrap_or(Vec3::Y);
            self.squash_amount = target;
            self.squash_permanent = self.squash_permanent.max(target * 0.25);
        }
    }
}

#[derive(Default)]
pub(super) struct SpatialGrid2D {
    cells: HashMap<IVec2, Vec<usize>>,
}

impl SpatialGrid2D {
    #[inline]
    fn cell(pos: Vec3) -> IVec2 {
        (pos.xz() / SPATIAL_CELL_SIZE).floor().as_ivec2()
    }

    pub fn insert(&mut self, idx: usize, pos: Vec3, radius: f32) {
        let min_c = Self::cell(pos - Vec3::splat(radius));
        let max_c = Self::cell(pos + Vec3::splat(radius));
        for cx in min_c.x..=max_c.x {
            for cz in min_c.y..=max_c.y {
                self.cells.entry(ivec2(cx, cz)).or_default().push(idx);
            }
        }
    }

    pub fn query(&self, pos: Vec3, radius: f32, out: &mut Vec<usize>) {
        out.clear();
        let min_c = Self::cell(pos - Vec3::splat(radius));
        let max_c = Self::cell(pos + Vec3::splat(radius));
        for cx in min_c.x..=max_c.x {
            for cz in min_c.y..=max_c.y {
                if let Some(list) = self.cells.get(&ivec2(cx, cz)) {
                    for &idx in list {
                        if !out.contains(&idx) {
                            out.push(idx);
                        }
                    }
                }
            }
        }
    }
}

/// Integrates one dynamic body: gravity, air drag, fixed-scenery bounces, multi-point terrain support, and sleep.
pub(super) fn step_body(
    body: &mut DynamicBody,
    terrain: &Terrain,
    obstacles: Option<NearbyObstacles<'_>>,
    dt: f32,
) {
    body.hit_cooldown = (body.hit_cooldown - dt).max(0.0);
    body.relax_squash(dt);

    if body.sleeping {
        return;
    }

    // Gravity
    body.velocity.y -= GRAVITY * dt;

    // Aerodynamic drag
    let speed_sq = body.velocity.length_squared();
    if speed_sq > 1e-4 && body.aero_area_cd > 0.0 {
        let speed = speed_sq.sqrt();
        let drag_accel = (0.5 * AIR_DENSITY * body.aero_area_cd * speed_sq * body.inv_mass)
            .min(speed / dt * 0.5);
        body.velocity -= (body.velocity / speed) * (drag_accel * dt);
    }

    // Gentle angular damping in air
    body.angular_velocity *= (1.0 - 0.55 * dt).clamp(0.0, 1.0);

    // Fixed scenery bounce (trees, walls, fences, rigid rocks)
    let move_step = body.velocity * dt;
    if let Some(obs) = obstacles
        && move_step.length_squared() > 1e-10
    {
        let corners = body.world_obb_corners();
        if let Some(hit) = obs.panel_box_hit(&corners, move_step) {
            let vn = body.velocity_at(hit.point).dot(hit.normal);
            if vn < 0.0 {
                let arm = hit.point - body.position;
                let w = body.inv_mass_at(arm, hit.normal);
                let rest = if vn < -1.0 { body.restitution } else { 0.0 };
                let j = -(1.0 + rest) * vn / w.max(1e-6);
                let impulse = hit.normal * j;
                body.apply_impulse_at(impulse, hit.point);
                let v_rel = body.velocity_at(hit.point);
                let vt = v_rel - hit.normal * v_rel.dot(hit.normal);
                if let Some(t_dir) = vt.try_normalize() {
                    let wt = body.inv_mass_at(arm, t_dir);
                    let jt = (vt.length() / wt.max(1e-6)).min(body.friction * j);
                    body.apply_impulse_at(-t_dir * jt, hit.point);
                }
                body.position += hit.normal * 0.01;
            }
        }
    }

    // Integrate pose
    body.position += body.velocity * dt;
    let w_mag = body.angular_velocity.length();
    if w_mag > 1e-5 {
        let clamped_w = w_mag.min(28.0);
        if clamped_w < w_mag {
            body.angular_velocity *= clamped_w / w_mag;
        }
        body.rotation =
            (Quat::from_scaled_axis(body.angular_velocity * dt) * body.rotation).normalize();
    }

    // Multi-point terrain contact & smooth cylinder rolling
    let mut supported = false;
    let mut sample_points = [Vec3::ZERO; 20];
    let mut sample_is_roll_ring = [false; 20];
    let mut sample_count = 0usize;

    let ground_normal_hint = terrain
        .ground(body.position.xz(), body.position.y)
        .map_or(Vec3::Y, |g| g.normal);

    match body.shape {
        BodyShape::Box { half_extents: h } => {
            for sz in [-1.0_f32, 1.0] {
                for sy in [-1.0_f32, 1.0] {
                    for sx in [-1.0_f32, 1.0] {
                        sample_points[sample_count] =
                            body.position + body.rotation * vec3(sx * h.x, sy * h.y, sz * h.z);
                        sample_count += 1;
                    }
                }
            }
            if h.x.max(h.z) > 0.5 {
                sample_points[sample_count] = body.position + body.rotation * vec3(0.0, -h.y, 0.0);
                sample_count += 1;
                sample_points[sample_count] = body.position + body.rotation * vec3(0.0, h.y, 0.0);
                sample_count += 1;
            }
        }
        // Use analytic lowest generatrix points when the cylinder rests on its side so octagon
        // facets never impede smooth rolling; keep end rings when upright or tilted.
        BodyShape::Cylinder {
            radius,
            half_height,
        } => {
            let axis_y = (body.rotation * Vec3::Y).y.abs();
            let local_down = body.rotation.conjugate() * (-ground_normal_hint);
            let radial = vec3(local_down.x, 0.0, local_down.z);
            if let Some(r_dir) = radial.try_normalize() {
                for end in [-0.90_f32, 0.90] {
                    sample_points[sample_count] = body.position
                        + body.rotation * (r_dir * radius + Vec3::Y * (end * half_height));
                    sample_is_roll_ring[sample_count] = true;
                    sample_count += 1;
                }
            }
            if axis_y >= 0.35 {
                for end in [-1.0_f32, 1.0] {
                    for k in 0..8 {
                        let ang = k as f32 * std::f32::consts::TAU / 8.0;
                        let (s, c) = ang.sin_cos();
                        sample_points[sample_count] =
                            body.position + body.rotation * vec3(c * radius, end * half_height, s * radius);
                        sample_is_roll_ring[sample_count] = false;
                        sample_count += 1;
                    }
                }
            }
        }
    }

    let is_cylinder = matches!(body.shape, BodyShape::Cylinder { .. });
    let mut deepest = 0.0_f32;
    let mut deepest_normal = Vec3::Y;

    for _iter in 0..2 {
        for i in 0..sample_count {
            let p = sample_points[i];
            let Some(g) = terrain.ground(p.xz(), p.y) else {
                continue;
            };
            let depth = g.height + 0.008 - p.y;
            if depth <= 0.0 {
                continue;
            }
            supported = true;
            if depth > deepest {
                deepest = depth;
                deepest_normal = g.normal;
            }
            let n = g.normal;
            let arm = p - body.position;
            let v_rel = body.velocity_at(p);
            let vn = v_rel.dot(n);
            let bias_v = ((depth - TERRAIN_SLOP_M).max(0.0) * 14.0).min(1.5);
            if vn < bias_v {
                let w_n = body.inv_mass_at(arm, n);
                let rest = if vn < -1.1 { body.restitution } else { 0.0 };
                let j_n = (-(1.0 + rest) * vn.min(0.0) + bias_v) / w_n.max(1e-6);
                body.apply_impulse_at(n * j_n, p);

                let vt = v_rel - n * vn;
                let vt_len = vt.length();
                if vt_len > 1e-4 {
                    let t_dir = vt / vt_len;
                    let mu = body.friction;
                    let w_t = body.inv_mass_at(arm, t_dir);
                    let j_t = (vt_len / w_t.max(1e-6)).min(mu * j_n);
                    body.apply_impulse_at(-t_dir * j_t, p);
                }
            }
        }
    }
    let _ = &sample_is_roll_ring;

    if deepest > 0.012 {
        let corr = ((deepest - 0.012) * 0.30).min(0.025);
        body.position += deepest_normal * corr;
    }
    if supported {
        // Rolling / resting damping when in contact with ground
        if is_cylinder {
            body.angular_velocity *= (1.0 - 0.35 * dt).clamp(0.0, 1.0);
            body.velocity *= (1.0 - 0.25 * dt).clamp(0.0, 1.0);
        } else if body.compliant.is_some() {
            body.angular_velocity *= (1.0 - 5.5 * dt).clamp(0.0, 1.0);
            body.velocity *= (1.0 - 1.6 * dt).clamp(0.0, 1.0);
        } else {
            body.angular_velocity *= (1.0 - 3.2 * dt).clamp(0.0, 1.0);
            body.velocity *= (1.0 - 1.4 * dt).clamp(0.0, 1.0);
        }
    }

    // Sleep hysteresis
    if body.position.y < body.rest_origin.y - OUT_OF_WORLD_DROP_M {
        body.velocity = Vec3::ZERO;
        body.angular_velocity = Vec3::ZERO;
        body.sleeping = true;
        return;
    }

    let linear_sq = body.velocity.length_squared();
    let angular_sq = body.angular_velocity.length_squared();
    if supported && linear_sq < SLEEP_LINEAR_SQ && angular_sq < SLEEP_ANGULAR_SQ {
        body.sleep_timer += dt;
        if body.sleep_timer >= SLEEP_DELAY_S {
            body.velocity = Vec3::ZERO;
            body.angular_velocity = Vec3::ZERO;
            body.sleeping = true;
        }
    } else {
        body.sleep_timer = 0.0;
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct CarBodyHit {
    pub world_point: Vec3,
    pub world_normal: Vec3,
    pub local_point: Vec3,
    pub local_normal: Vec3,
    pub approach_speed: f32,
    pub energy_j: f32,
    pub car_dv_xz: Vec2,
    pub car_dyaw: f32,
    pub linear_impulse_on_body: Vec3,
    pub angular_impulse_on_body: Vec3,
    pub compliant: bool,
    pub penetration_m: f32,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct WheelBodyHit {
    pub world_point: Vec3,
    pub linear_impulse_on_body: Vec3,
    pub angular_impulse_on_body: Vec3,
    pub car_up_dv: f32,
}

fn sat_obb_vs_aabb(
    body_center_local: Vec3,
    body_axes_local: Mat3,
    body_half: Vec3,
    aabb_min: Vec3,
    aabb_max: Vec3,
    horizontal_only: bool,
) -> Option<(f32, Vec3, Vec3)> {
    let aabb_center = (aabb_min + aabb_max) * 0.5;
    let aabb_half = (aabb_max - aabb_min) * 0.5;
    let d = body_center_local - aabb_center;

    let b0 = body_axes_local.x_axis;
    let b1 = body_axes_local.y_axis;
    let b2 = body_axes_local.z_axis;
    let a_axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let b_axes = [b0, b1, b2];

    let mut min_overlap = f32::INFINITY;
    let mut best_axis = Vec3::Z;

    let mut test_axis = |axis: Vec3| -> bool {
        let len_sq = axis.length_squared();
        if len_sq < 1e-8 {
            return true;
        }
        let n = axis / len_sq.sqrt();
        let ra = aabb_half.x * n.x.abs() + aabb_half.y * n.y.abs() + aabb_half.z * n.z.abs();
        let rb = body_half.x * n.dot(b0).abs()
            + body_half.y * n.dot(b1).abs()
            + body_half.z * n.dot(b2).abs();
        let dist = d.dot(n).abs();
        let overlap = ra + rb - dist;
        if overlap <= 0.0 {
            return false;
        }
        if overlap < min_overlap {
            min_overlap = overlap;
            // Normal points from car AABB toward dynamic body
            best_axis = if d.dot(n) >= 0.0 { n } else { -n };
        }
        true
    };

    if horizontal_only {
        // First confirm real overlap on Y so non-overlapping bodies are rejected cleanly.
        let ra_y = aabb_half.y;
        let rb_y = body_half.x * b0.y.abs() + body_half.y * b1.y.abs() + body_half.z * b2.y.abs();
        if ra_y + rb_y - d.y.abs() <= 0.0 {
            return None;
        }
        for a in [Vec3::X, Vec3::Z] {
            if !test_axis(a) {
                return None;
            }
        }
        for b in b_axes {
            let bh = b.with_y(0.0);
            if bh.length_squared() > 0.04 && !test_axis(bh) {
                return None;
            }
        }
    } else {
        for a in a_axes {
            if !test_axis(a) {
                return None;
            }
        }
        for b in b_axes {
            if !test_axis(b) {
                return None;
            }
        }
        for a in a_axes {
            for b in b_axes {
                if !test_axis(a.cross(b)) {
                    return None;
                }
            }
        }
    }

    // Center contact on tangent axes so face-to-face impacts never pick an extreme corner lever arm.
    let axis_sign = |dot: f32| {
        if dot > 0.05 {
            -1.0
        } else if dot < -0.05 {
            1.0
        } else {
            0.0
        }
    };
    let sign_b = vec3(
        axis_sign(best_axis.dot(b0)),
        axis_sign(best_axis.dot(b1)),
        axis_sign(best_axis.dot(b2)),
    );
    let support_b = body_center_local
        + b0 * (sign_b.x * body_half.x)
        + b1 * (sign_b.y * body_half.y)
        + b2 * (sign_b.z * body_half.z);
    let contact_local = support_b.clamp(aabb_min, aabb_max);
    Some((min_overlap, best_axis, contact_local))
}

fn cylinder_vs_aabb_local(
    cyl_center: Vec3,
    cyl_axis: Vec3,
    radius: f32,
    half_height: f32,
    aabb_min: Vec3,
    aabb_max: Vec3,
) -> Option<(f32, Vec3, Vec3)> {
    // Expand AABB by cylinder radius and sample/optimize closest point on cylinder axis segment
    let a0 = cyl_center - cyl_axis * half_height;
    let a1 = cyl_center + cyl_axis * half_height;
    let mut best_dist_sq = f32::INFINITY;
    let mut best_seg_pt = cyl_center;
    let mut best_box_pt = cyl_center.clamp(aabb_min, aabb_max);
    for i in 0..=4 {
        let t = i as f32 * 0.25;
        let seg_p = a0.lerp(a1, t);
        let box_p = seg_p.clamp(aabb_min, aabb_max);
        let d2 = seg_p.distance_squared(box_p);
        if d2 < best_dist_sq {
            best_dist_sq = d2;
            best_seg_pt = seg_p;
            best_box_pt = box_p;
        }
    }
    let d_vec = best_seg_pt - best_box_pt;
    let dist = d_vec.length();
    if dist >= radius {
        return None;
    }
    if dist > 1e-4 {
        let normal = d_vec / dist;
        let pen = radius - dist;
        return Some((pen, normal, best_box_pt));
    }
    // Axis center lies inside the car AABB: push out along smallest AABB face overlap
    let overlaps = [
        (aabb_max.x - best_seg_pt.x + radius, Vec3::X),
        (best_seg_pt.x - aabb_min.x + radius, Vec3::NEG_X),
        (aabb_max.y - best_seg_pt.y + radius, Vec3::Y),
        (best_seg_pt.y - aabb_min.y + radius, Vec3::NEG_Y),
        (aabb_max.z - best_seg_pt.z + radius, Vec3::Z),
        (best_seg_pt.z - aabb_min.z + radius, Vec3::NEG_Z),
    ];
    let (pen, normal) = overlaps
        .into_iter()
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap_or((radius, Vec3::Z));
    Some((pen, normal, best_seg_pt.clamp(aabb_min, aabb_max)))
}

#[allow(clippy::too_many_arguments)]
pub(super) fn collide_car_chassis(
    body: &mut DynamicBody,
    car: &mut Car,
    car_pose: CarPose,
    axles: Axles,
    car_body_min: Vec3,
    car_body_max: Vec3,
    terrain: &Terrain,
    dt: f32,
) -> Option<CarBodyHit> {
    let car_center = (car_body_min + car_body_max) * 0.5;
    let car_radius = ((car_body_max - car_body_min) * 0.5).length();
    let max_dist = car_radius + body.bounding_radius + 0.35;
    let car_center_world = car_pose.position + car_pose.rotation * car_center;
    if body.position.distance_squared(car_center_world) > max_dist * max_dist {
        return None;
    }

    let inv_car_rot = car_pose.rotation.conjugate();
    let body_center_local = inv_car_rot * (body.position - car_pose.position);
    let body_rot_local = (inv_car_rot * body.rotation).normalize();
    let body_axes_local = Mat3::from_quat(body_rot_local);

    let vert_ext_local = body.shape.vertical_extent(body_rot_local);
    let body_top_local = body_center_local.y + vert_ext_local;
    let body_bot_local = body_center_local.y - vert_ext_local;
    let vertical_hull_overlap =
        body_top_local > car_body_min.y + 0.08 && body_bot_local < car_body_max.y - 0.08;
    let horizontal_sat = body.compliant.is_some() && vertical_hull_overlap;

    let (pen, mut local_normal, contact_local) = match body.shape {
        BodyShape::Box { half_extents } => sat_obb_vs_aabb(
            body_center_local,
            body_axes_local,
            half_extents,
            car_body_min,
            car_body_max,
            horizontal_sat,
        )?,
        BodyShape::Cylinder {
            radius,
            half_height,
        } => {
            let (p, mut n, c) = cylinder_vs_aabb_local(
                body_center_local,
                body_axes_local.y_axis,
                radius,
                half_height,
                car_body_min,
                car_body_max,
            )?;
            if horizontal_sat && n.y.abs() > 0.25 {
                let horiz_n = n.with_y(0.0).try_normalize().unwrap_or_else(|| {
                    (body_center_local - car_center)
                        .with_y(0.0)
                        .try_normalize()
                        .unwrap_or(Vec3::Z)
                });
                n = horiz_n;
            }
            (p, n, c)
        }
    };

    // Wake immediately on any contact with the car!
    body.wake();

    let world_point = car_pose.position + car_pose.rotation * contact_local;
    let ground_h = terrain
        .ground(body.position.xz(), body.position.y)
        .map_or(body.position.y - 1.0, |g| g.height);
    let body_vert_half = body.shape.vertical_extent(body.rotation);
    let body_bottom = body.position.y - body_vert_half;
    let flat_on_ground = body_bottom <= ground_h + 0.16 && body_vert_half <= 0.42;

    // Critical guard: never push a flat panel/bollard resting on the ground straight into -Y!
    if local_normal.y < -0.5 && flat_on_ground {
        let horiz = (body_center_local - car_center).with_y(0.0);
        let push_dir = horiz.try_normalize().unwrap_or(Vec3::Z);
        let is_under_center = body_center_local.z > car_body_min.z + 0.35
            && body_center_local.z < car_body_max.z - 0.35
            && body_center_local.x > car_body_min.x + 0.25
            && body_center_local.x < car_body_max.x - 0.25;
        if is_under_center {
            // Flat debris directly under the floorpan: apply tangential drag + slight yaw/tip, no -Y crush
            let car_v = car.velocity;
            let v_rel = body.velocity - car_v;
            let drag = (-v_rel.with_y(0.0)).clamp_length_max(car_v.length() * 0.65);
            let j_drag = drag * body.mass_kg * (dt * 14.0).min(0.65);
            body.apply_impulse_at(j_drag + Vec3::Y * (0.15 * j_drag.length()), world_point);
            body.angular_velocity += vec3(0.0, push_dir.x * 2.2, 0.0) * dt;
            return Some(CarBodyHit {
                world_point,
                world_normal: Vec3::Y,
                local_point: contact_local,
                local_normal: Vec3::Y,
                approach_speed: v_rel.length(),
                energy_j: 0.0,
                car_dv_xz: Vec2::ZERO,
                car_dyaw: 0.0,
                linear_impulse_on_body: j_drag,
                angular_impulse_on_body: Vec3::ZERO,
                compliant: body.compliant.is_some(),
                penetration_m: pen,
            });
        } else {
            local_normal = (push_dir + Vec3::Y * 0.25).normalize();
        }
    }

    let mut world_normal = (car_pose.rotation * local_normal).normalize_or_zero();
    if body.compliant.is_some() && vertical_hull_overlap {
        world_normal.y = world_normal.y.clamp(-0.12, 0.12);
        world_normal = world_normal.try_normalize().unwrap_or(Vec3::Z);
    }
    let chassis = axles.chassis;
    let car_com = car_pose.position + car_pose.rotation * axles.center_of_mass;
    let arm_car = world_point - car_com;
    let arm_body = world_point - body.position;
    let v_car_pt = car.velocity + (car_pose.rotation * car.angular_speed).cross(arm_car);
    let v_body_pt = body.velocity_at(world_point);
    // Relative velocity of body wrt car along normal pointing from car toward body
    let v_rel = v_body_pt - v_car_pt;
    let vn = v_rel.dot(world_normal);

    let w_car = chassis.inverse_mass_at(car_pose.rotation, arm_car, world_normal);
    let w_body = body.inv_mass_at(arm_body, world_normal);
    let w_sum = (w_car + w_body).max(1e-6);
    let m_eff = 1.0 / w_sum;

    let mut energy_j = 0.0_f32;
    let mut car_dv_xz = Vec2::ZERO;
    let mut car_dyaw = 0.0_f32;
    let mut linear_imp_body = Vec3::ZERO;
    let mut angular_imp_body = Vec3::ZERO;
    let approach_speed = (-vn).max(0.0);

    if let Some(spec) = body.compliant {
        // Progressive depth-gated elasto-plastic contact (soft & heavy straw bales, rubber tire stacks).
        body.record_squash(-world_normal, pen);
        let max_comp = spec.max_compression_m.max(0.05);
        let depth_frac = (pen / max_comp).clamp(0.0, 1.0);
        let ramp = depth_frac.powf(1.35);
        let omega = spec.stiffness_per_mass.sqrt();
        let k = m_eff * spec.stiffness_per_mass;
        let c = 2.0 * spec.damping_ratio * m_eff * omega;
        let damp_gate = 0.12 + 0.88 * depth_frac;
        let f_spring = k * max_comp * ramp;
        let f_damp = (c * damp_gate * approach_speed).min(k * max_comp * 2.4);
        let mut f_n = (f_spring + f_damp).max(0.0);
        if pen > max_comp {
            let excess = pen - max_comp;
            f_n += 2.5 * k * excess;
            // Gentle anti-tunneling nudge only at extreme excess, capped small per substep.
            if excess > 0.06 {
                let sep = ((excess - 0.06) * 0.28).min(0.025);
                let body_share = w_body / w_sum;
                body.position += world_normal * (sep * body_share);
            }
        }
        let j_n = (f_n * dt).min(m_eff * (approach_speed * 0.95 + 0.35));
        let imp_body = world_normal * j_n;
        let old_car_v = car.velocity;
        let old_car_w = car.angular_speed;

        // Moderate vertical lever arm on the bale so heavy bales slide and tip naturally.
        let bale_point = world_point.with_y(body.position.y + (world_point.y - body.position.y) * 0.45);
        let bale_arm = bale_point - body.position;
        body.apply_impulse_at(imp_body, bale_point);
        linear_imp_body += imp_body;
        angular_imp_body += bale_arm.cross(imp_body);

        // Linear reaction on car; attenuate roll/pitch torques so soft bales never launch/flip the car.
        let mut local_arm_car = car_pose.rotation.conjugate() * arm_car;
        local_arm_car.y *= 0.15;
        let world_arm_car_mod = car_pose.rotation * local_arm_car;
        let car_inertia = Vec3::from_array(chassis.inertia_kg_m2);

        car.velocity += chassis.inverse_mass(car_pose.rotation, -imp_body);
        let mut m_local = car_pose.rotation.conjugate() * world_arm_car_mod.cross(-imp_body);
        m_local.x *= 0.18;
        m_local.z *= 0.18;
        m_local.y *= 0.55;
        car.angular_speed += m_local / car_inertia;

        // Tangential friction uses lower fender-vs-straw sliding friction (spec.car_friction),
        // keeping high ground drag (body.friction) separate for bale-vs-terrain sliding.
        let vt = v_rel - world_normal * vn;
        let vt_len = vt.length();
        if vt_len > 1e-4 && j_n > 0.0 {
            let t_dir = vt / vt_len;
            let wt = chassis.inverse_mass_at(car_pose.rotation, arm_car, t_dir)
                + body.inv_mass_at(bale_arm, t_dir);
            let jt = (vt_len / wt.max(1e-6)).min(spec.car_friction * j_n);
            let t_imp = -t_dir * jt;
            body.apply_impulse_at(t_imp, bale_point);
            linear_imp_body += t_imp;
            angular_imp_body += bale_arm.cross(t_imp);
            car.velocity += chassis.inverse_mass(car_pose.rotation, -t_imp);
            let mut tm_local = car_pose.rotation.conjugate() * world_arm_car_mod.cross(-t_imp);
            tm_local.x *= 0.18;
            tm_local.z *= 0.18;
            tm_local.y *= 0.55;
            car.angular_speed += tm_local / car_inertia;
        }

        let max_w = match body.shape {
            BodyShape::Box { .. } => 6.5,
            BodyShape::Cylinder { .. } => 10.0,
        };
        let bw = body.angular_velocity.length();
        if bw > max_w {
            body.angular_velocity *= max_w / bw;
        }

        // Exact energy dissipated in the compliant contact (bounded by relative kinetic energy)
        let ke_rel = 0.5 * m_eff * approach_speed * approach_speed;
        energy_j = (j_n * (approach_speed - 0.5 * j_n * w_sum).max(0.0)).min(ke_rel);
        car_dv_xz = (car.velocity - old_car_v).xz();
        car_dyaw = car.angular_speed.y - old_car_w.y;
    } else {
        // Rigid body impulse + separation
        let body_share = w_body / w_sum;
        let sep = (pen - TERRAIN_SLOP_M).max(0.0) * 0.85;
        body.position += world_normal * (sep * body_share + if flat_on_ground { 0.004 } else { 0.0 });
        if flat_on_ground && body.position.y < ground_h + body_vert_half {
            body.position.y = ground_h + body_vert_half;
        }
        if vn < 0.0 {
            let rest = if approach_speed > 1.2 {
                body.restitution
            } else {
                0.0
            };
            let j_n = (1.0 + rest) * approach_speed / w_sum;
            let imp_body = world_normal * j_n;
            let old_car_v = car.velocity;
            let old_car_w = car.angular_speed;

            body.apply_impulse_at(imp_body, world_point);
            linear_imp_body += imp_body;
            angular_imp_body += arm_body.cross(imp_body);

            car.velocity += chassis.inverse_mass(car_pose.rotation, -imp_body);
            car.angular_speed += car_pose.rotation.conjugate()
                * chassis.inverse_inertia(car_pose.rotation, arm_car.cross(-imp_body));

            // Tangential friction
            let vt = v_rel - world_normal * vn;
            let vt_len = vt.length();
            if vt_len > 1e-4 {
                let t_dir = vt / vt_len;
                let wt = chassis.inverse_mass_at(car_pose.rotation, arm_car, t_dir)
                    + body.inv_mass_at(arm_body, t_dir);
                let jt = (vt_len / wt.max(1e-6)).min(body.friction * j_n);
                let t_imp = -t_dir * jt;
                body.apply_impulse_at(t_imp, world_point);
                linear_imp_body += t_imp;
                angular_imp_body += arm_body.cross(t_imp);
                car.velocity += chassis.inverse_mass(car_pose.rotation, -t_imp);
                car.angular_speed += car_pose.rotation.conjugate()
                    * chassis.inverse_inertia(car_pose.rotation, arm_car.cross(-t_imp));
            }

            energy_j = (j_n * (approach_speed - 0.5 * j_n * w_sum).max(0.0)).max(0.0);
            car_dv_xz = (car.velocity - old_car_v).xz();
            car_dyaw = car.angular_speed.y - old_car_w.y;
        }
    }

    Some(CarBodyHit {
        world_point,
        world_normal,
        local_point: contact_local,
        local_normal,
        approach_speed,
        energy_j,
        car_dv_xz,
        car_dyaw,
        linear_impulse_on_body: linear_imp_body,
        angular_impulse_on_body: angular_imp_body,
        compliant: body.compliant.is_some(),
        penetration_m: pen,
    })
}

/// Tests all 4 wheels (FL, FR, RL, RR) against low/flat bodies resting on the road.
/// Running over a hood edge, bumper, or broken bollard flips/pivots/flings it under the tire tread.
pub(super) fn collide_car_wheels(
    body: &mut DynamicBody,
    car: &mut Car,
    car_pose: CarPose,
    axles: Axles,
    dt: f32,
) -> Option<WheelBodyHit> {
    // Wheel-over-debris only applies to low, light flat debris (hoods, bumpers, broken plastic bollards, sign boards),
    // NEVER to tall/heavy compliant props like hay bales or concrete bollards.
    if body.compliant.is_some()
        || body.mass_kg > 45.0
        || body.shape.vertical_extent(body.rotation) > 0.35
    {
        return None;
    }
    let quick_r = 2.6 + body.bounding_radius;
    if body.position.distance_squared(car_pose.position) > quick_r * quick_r {
        return None;
    }
    let body_inv_rot = body.rotation.conjugate();
    let half = body.shape.obb_half_extents();
    let chassis = axles.chassis;
    let car_com = car_pose.position + car_pose.rotation * axles.center_of_mass;
    let mut result: Option<WheelBodyHit> = None;

    for i in 0..4 {
        let strut = axles.wheels[i];
        let r_w = strut.free_radius;
        let hw = axles.wheel_widths[i] * 0.5;
        let hub_local = strut.hub + car_pose.wheels[i].offset;
        let hub_world = car_pose.position + car_pose.rotation * hub_local;
        let steer_ang = if i < 2 { car.steering } else { 0.0 };
        let w_fwd = (car_pose.rotation * Quat::from_rotation_y(steer_ang) * Vec3::Z).normalize_or_zero();

        // Transform wheel center into body local space
        let w_in_body = body_inv_rot * (hub_world - body.position);
        let closest_local = match body.shape {
            BodyShape::Box { half_extents: h } => w_in_body.clamp(-h, h),
            BodyShape::Cylinder {
                radius,
                half_height,
            } => {
                let y = w_in_body.y.clamp(-half_height, half_height);
                let xz = vec2(w_in_body.x, w_in_body.z);
                let d = xz.length();
                if d > radius && d > 1e-5 {
                    vec3(xz.x * radius / d, y, xz.y * radius / d)
                } else {
                    vec3(xz.x, y, xz.y)
                }
            }
        };
        let contact_world = body.position + body.rotation * closest_local;
        let delta = hub_world - contact_world;
        let horiz_delta = (delta - w_fwd * delta.dot(w_fwd)).with_y(0.0);
        let lat_dist = horiz_delta.length();
        if delta.length() > r_w + 0.08 || lat_dist > hw + 0.14 {
            continue;
        }
        // Only treat wheel-on-body contact when the wheel is above or grazing the body bottom
        let body_bottom = body.position.y - body.shape.vertical_extent(body.rotation);
        if hub_world.y < body_bottom - 0.10 {
            continue;
        }

        body.wake();
        let arm_car = hub_world - car_com;
        let v_hub = car.velocity + (car_pose.rotation * car.angular_speed).cross(arm_car);
        // Tire tread velocity at the contact patch (opposite to forward rolling speed when driven)
        let v_tread = v_hub - w_fwd * (car.wheels[i].spin_rate * r_w);
        let v_body = body.velocity_at(contact_world);
        let rel = v_tread - v_body;

        // Lateral nudge pushes debris away from wheel center line; tread velocity flings it back
        let arm_body = contact_world - body.position;
        let eff_mass = body.mass_kg.min(80.0);
        let tread_imp = rel * (eff_mass * (dt * 18.0).min(0.45));
        let edge_leverage = arm_body.xz().length();
        let tip_up = if edge_leverage > 0.12 && half.y < 0.35 {
            Vec3::Y * (eff_mass * (0.45 + v_hub.length() * 0.12) * dt * 12.0).min(eff_mass * 2.4)
        } else {
            Vec3::ZERO
        };
        let total_imp = (tread_imp + tip_up).clamp_length_max(eff_mass * 14.0);
        body.apply_impulse_at(total_imp, contact_world);
        if edge_leverage > 0.12 {
            // Extra lever flip impulse for flat hoods/boards stepped on at an edge
            let flip_axis = Vec3::Y.cross(arm_body.with_y(0.0)).normalize_or_zero();
            body.angular_velocity += flip_axis * (v_hub.length() * 0.22 * dt * 12.0).min(6.0);
        }

        // Subtle upward wheel bump reaction on car (never launches car)
        let thickness = (body.shape.vertical_extent(body.rotation) * 2.0).clamp(0.04, 0.35);
        let up_dv = (0.04 + thickness * 0.9 + 0.012 * v_hub.length())
            .clamp(0.05, 0.55)
            * (body.mass_kg / (body.mass_kg + 12.0)).clamp(0.15, 1.0);
        if result.is_none() {
            let car_imp = Vec3::Y * (up_dv * chassis.mass_kg * 0.22);
            car.velocity += chassis.inverse_mass(car_pose.rotation, car_imp);
            car.angular_speed += car_pose.rotation.conjugate()
                * chassis.inverse_inertia(car_pose.rotation, arm_car.cross(car_imp));
        }

        result = Some(WheelBodyHit {
            world_point: contact_world,
            linear_impulse_on_body: total_imp,
            angular_impulse_on_body: arm_body.cross(total_imp),
            car_up_dv: up_dv,
        });
    }
    result
}

/// Applies aerodynamic wake suction/push when a fast car passes close to a lightweight body (< 28 kg).
pub(super) fn apply_car_wake(
    body: &mut DynamicBody,
    car: &Car,
    car_pose: CarPose,
    dt: f32,
) -> bool {
    let speed = car.horizontal_speed();
    if speed < 11.0 || body.mass_kg > 28.0 || body.aero_area_cd <= 0.02 {
        return false;
    }
    let inv_rot = car_pose.rotation.conjugate();
    let local = inv_rot * (body.position - car_pose.position);
    if local.x.abs() > 3.2 || local.z < -8.0 || local.z > 2.0 || local.y.abs() > 2.2 {
        return false;
    }
    // Distance from car hull envelope (half-width ~0.9m, rear ~-2.0m)
    let dx = (local.x.abs() - 0.90).max(0.0);
    let dz = if local.z < -2.0 {
        (-2.0 - local.z) * 0.45
    } else {
        (local.z - 1.8).max(0.0)
    };
    let dy = (local.y.abs() - 0.70).max(0.0);
    let d_eff = (dx * dx + dy * dy + dz * dz).sqrt().max(0.65);

    let falloff = (0.85 / (d_eff * d_eff)).min(1.5);
    let v_air = (speed * 0.62 * falloff).min(speed * 0.9);
    let f_mag = (0.5 * AIR_DENSITY * body.aero_area_cd * v_air * v_air).min(22.0 * body.mass_kg);

    // Wake wake-up threshold: overcome static friction partially before lifting/sliding
    let static_break = 0.35 * body.friction * body.mass_kg * GRAVITY;
    if body.sleeping && f_mag < static_break {
        return false;
    }
    body.wake();

    let car_fwd = (car_pose.rotation * Vec3::Z).with_y(0.0).normalize_or_zero();
    let car_right = (car_pose.rotation * Vec3::X).with_y(0.0).normalize_or_zero();
    let side_sgn = if local.x >= 0.0 { 1.0 } else { -1.0 };
    // Vortex swirl: slight rear follow + inward suction behind tail + brief turbulent lift
    let lat_push = if local.z < -1.8 { -0.25 } else { 0.35 } * side_sgn;
    let force_dir = (car_fwd * 0.78 + car_right * lat_push + Vec3::Y * 0.36).normalize_or_zero();
    let impulse = force_dir * (f_mag * dt);
    let lift_point = body.position + car_fwd * 0.18 + Vec3::Y * 0.06;
    body.apply_impulse_at(impulse, lift_point);
    true
}

/// Wakes sleeping bodies supported above or touching a moved/active body so stacks collapse naturally.
pub(super) fn wake_supported_neighbors(
    mover_idx: usize,
    mover: &DynamicBody,
    neighbor_indices: &[usize],
    get_pos_radius: impl Fn(usize) -> Option<(Vec3, f32, bool)>,
    mut wake_fn: impl FnMut(usize),
) {
    if mover.sleeping {
        return;
    }
    let moved_dist = mover.position.distance(mover.rest_origin);
    if moved_dist < 0.02 && mover.velocity.length_squared() < 0.06 {
        return;
    }
    for &other_idx in neighbor_indices {
        if other_idx == mover_idx {
            continue;
        }
        let Some((other_pos, other_r, other_sleeping)) = get_pos_radius(other_idx) else {
            continue;
        };
        if !other_sleeping {
            continue;
        }
        let r_sum = mover.bounding_radius + other_r + 0.15;
        if mover.position.xz().distance_squared(other_pos.xz()) <= r_sum * r_sum
            && other_pos.y >= mover.position.y - 0.15
        {
            wake_fn(other_idx);
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct PairHit {
    pub point: Vec3,
    pub normal: Vec3,
    pub approach_speed: f32,
}

fn sat_obb_vs_obb(
    pos_a: Vec3,
    rot_a: Quat,
    half_a: Vec3,
    pos_b: Vec3,
    rot_b: Quat,
    half_b: Vec3,
) -> Option<(f32, Vec3)> {
    let ma = Mat3::from_quat(rot_a);
    let mb = Mat3::from_quat(rot_b);
    let axes_a = [ma.x_axis, ma.y_axis, ma.z_axis];
    let axes_b = [mb.x_axis, mb.y_axis, mb.z_axis];
    let d = pos_b - pos_a;
    let mut min_overlap = f32::INFINITY;
    let mut best_axis = Vec3::Y;

    let mut test_axis = |axis: Vec3| -> bool {
        let len_sq = axis.length_squared();
        if len_sq < 1e-8 {
            return true;
        }
        let n = axis / len_sq.sqrt();
        let ra = half_a.x * n.dot(axes_a[0]).abs()
            + half_a.y * n.dot(axes_a[1]).abs()
            + half_a.z * n.dot(axes_a[2]).abs();
        let rb = half_b.x * n.dot(axes_b[0]).abs()
            + half_b.y * n.dot(axes_b[1]).abs()
            + half_b.z * n.dot(axes_b[2]).abs();
        let overlap = ra + rb - d.dot(n).abs();
        if overlap <= 0.0 {
            return false;
        }
        if overlap < min_overlap {
            min_overlap = overlap;
            // Points from A toward B
            best_axis = if d.dot(n) >= 0.0 { n } else { -n };
        }
        true
    };

    for a in axes_a {
        if !test_axis(a) {
            return None;
        }
    }
    for b in axes_b {
        if !test_axis(b) {
            return None;
        }
    }
    for a in axes_a {
        for b in axes_b {
            if !test_axis(a.cross(b)) {
                return None;
            }
        }
    }
    Some((min_overlap, best_axis))
}

fn closest_points_on_segments(p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3) -> (Vec3, Vec3) {
    let d1 = p1 - p0;
    let d2 = q1 - q0;
    let r = p0 - q0;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let (s, t) = if a <= 1e-6 && e <= 1e-6 {
        (0.0, 0.0)
    } else if a <= 1e-6 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-6 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom != 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p0 + d1 * s, q0 + d2 * t)
}

pub(super) fn resolve_body_pair(a: &mut DynamicBody, b: &mut DynamicBody, dt: f32) -> Option<PairHit> {
    if a.sleeping && b.sleeping {
        return None;
    }
    let r_sum = a.bounding_radius + b.bounding_radius;
    if a.position.distance_squared(b.position) > r_sum * r_sum {
        return None;
    }

    let (pen, normal, contact_pt) = match (a.shape, b.shape) {
        (
            BodyShape::Cylinder {
                radius: ra,
                half_height: ha,
            },
            BodyShape::Cylinder {
                radius: rb,
                half_height: hb,
            },
        ) => {
            let aa = (a.rotation * Vec3::Y).normalize_or_zero();
            let ab = (b.rotation * Vec3::Y).normalize_or_zero();
            let (pa, pb) = closest_points_on_segments(
                a.position - aa * ha,
                a.position + aa * ha,
                b.position - ab * hb,
                b.position + ab * hb,
            );
            let d = pb - pa;
            let dist = d.length();
            let min_d = ra + rb;
            if dist >= min_d {
                return None;
            }
            let n = if dist > 1e-4 {
                d / dist
            } else {
                (b.position - a.position).try_normalize().unwrap_or(Vec3::Y)
            };
            (min_d - dist, n, (pa + pb) * 0.5)
        }
        _ => {
            let (pen, n) = sat_obb_vs_obb(
                a.position,
                a.rotation,
                a.shape.obb_half_extents(),
                b.position,
                b.rotation,
                b.shape.obb_half_extents(),
            )?;
            (pen, n, (a.position + b.position) * 0.5)
        }
    };

    // Wake the sleeping partner when struck by an active body!
    if !a.sleeping && b.sleeping && (a.velocity.length_squared() > 0.08 || pen > PAIR_COMPLIANT_SLOP_M) {
        b.wake();
    } else if !b.sleeping && a.sleeping && (b.velocity.length_squared() > 0.08 || pen > PAIR_COMPLIANT_SLOP_M) {
        a.wake();
    }

    let arm_a = contact_pt - a.position;
    let arm_b = contact_pt - b.position;
    // Relative velocity of B wrt A along normal A -> B
    let v_rel = b.velocity_at(contact_pt) - a.velocity_at(contact_pt);
    let vn = v_rel.dot(normal);
    let w_a = a.inv_mass_at(arm_a, normal);
    let w_b = b.inv_mass_at(arm_b, normal);
    let w_sum = (w_a + w_b).max(1e-6);
    let approach = (-vn).max(0.0);

    let either_compliant = a.compliant.is_some() || b.compliant.is_some();
    if either_compliant {
        // Soft damped separation with slop so CMR2's slightly overlapping initial hay bale stacks NEVER explode!
        let m_eff = 1.0 / w_sum;
        let eff_pen = (pen - PAIR_COMPLIANT_SLOP_M).max(0.0);
        let bias_v = (eff_pen * 4.5).min(1.2);
        let target_vn = approach + bias_v;
        let j_n = if target_vn > 0.0 {
            let stiff = 340.0_f32;
            let f_max = (m_eff * stiff * eff_pen + 2.0 * 0.85 * m_eff * stiff.sqrt() * approach).max(0.0);
            (f_max * dt).min(m_eff * target_vn * 0.85)
        } else {
            0.0
        };
        if j_n > 0.0 {
            let imp = normal * j_n;
            a.apply_impulse_at(-imp, contact_pt);
            b.apply_impulse_at(imp, contact_pt);
            let vt = v_rel - normal * vn;
            let vt_len = vt.length();
            if vt_len > 1e-4 {
                let t_dir = vt / vt_len;
                let wt = a.inv_mass_at(arm_a, t_dir) + b.inv_mass_at(arm_b, t_dir);
                let mu = a.friction.min(b.friction);
                let jt = (vt_len / wt.max(1e-6)).min(mu * j_n);
                let t_imp = t_dir * jt;
                a.apply_impulse_at(t_imp, contact_pt);
                b.apply_impulse_at(-t_imp, contact_pt);
            }
        }
        if eff_pen > 0.005 {
            let corr = (eff_pen * 0.12).min(0.012);
            let sa = w_a / w_sum;
            let sb = w_b / w_sum;
            a.position -= normal * (corr * sa);
            b.position += normal * (corr * sb);
        }
    } else {
        let sep = (pen - TERRAIN_SLOP_M).max(0.0) * 0.6;
        let sa = w_a / w_sum;
        let sb = w_b / w_sum;
        a.position -= normal * (sep * sa);
        b.position += normal * (sep * sb);
        if vn < 0.0 {
            let rest = if approach > 1.0 {
                a.restitution.min(b.restitution)
            } else {
                0.0
            };
            let j_n = (1.0 + rest) * approach / w_sum;
            let imp = normal * j_n;
            a.apply_impulse_at(-imp, contact_pt);
            b.apply_impulse_at(imp, contact_pt);
            let vt = v_rel - normal * vn;
            let vt_len = vt.length();
            if vt_len > 1e-4 {
                let t_dir = vt / vt_len;
                let wt = a.inv_mass_at(arm_a, t_dir) + b.inv_mass_at(arm_b, t_dir);
                let mu = a.friction.min(b.friction);
                let jt = (vt_len / wt.max(1e-6)).min(mu * j_n);
                let t_imp = t_dir * jt;
                a.apply_impulse_at(t_imp, contact_pt);
                b.apply_impulse_at(-t_imp, contact_pt);
            }
        }
    }

    Some(PairHit {
        point: contact_pt,
        normal,
        approach_speed: approach,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::{
        physics::STEP,
        terrain::{ASPHALT, Ground},
    };

    fn flat_terrain() -> Terrain {
        Terrain::from_geometry(
            vec![
                vec3(-80.0, 0.0, -80.0),
                vec3(80.0, 0.0, -80.0),
                vec3(80.0, 0.0, 80.0),
                vec3(-80.0, 0.0, 80.0),
            ],
            [(ASPHALT, vec![[0, 1, 2], [0, 2, 3]])],
        )
    }

    fn sloped_terrain() -> Terrain {
        // Plane descending along +X: y = 4.0 - 0.2 * x (height 4.0 at x=0, 0.0 at x=20, 8.0 at x=-20)
        Terrain::from_geometry(
            vec![
                vec3(-40.0, 12.0, -40.0),
                vec3(40.0, -4.0, -40.0),
                vec3(40.0, -4.0, 40.0),
                vec3(-40.0, 12.0, 40.0),
            ],
            [(ASPHALT, vec![[0, 1, 2], [0, 2, 3]])],
        )
    }

    fn test_axles() -> Axles {
        Axles::new(
            [
                vec3(0.76, -0.323, 1.16),
                vec3(-0.76, -0.323, 1.16),
                vec3(0.76, -0.323, -1.29),
                vec3(-0.76, -0.323, -1.29),
            ],
            [0.327; 4],
        )
    }

    #[test]
    fn cylinder_rolls_smoothly_down_slope() {
        let terrain = sloped_terrain();
        // Horizontal cylinder with local +Y axis aligned along world Z so it rolls along +X
        let rest_rot = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
        let h_y = terrain.ground(vec2(0.0, 0.0), 10.0).unwrap().height + 0.85;
        let mut bale = DynamicBody::new(
            vec3(0.0, h_y, 0.0),
            rest_rot,
            BodyShape::Cylinder {
                radius: 0.8,
                half_height: 0.72,
            },
            480.0,
            0.78,
            0.05,
            1.8,
            Some(CompliantSpec::STRAW),
        );
        bale.wake();
        for _ in 0..180 {
            step_body(&mut bale, &terrain, None, STEP);
        }
        assert!(
            bale.position.x > 0.9,
            "horizontal cylinder should roll down slope along +X, got x={:.3} vel={:?} w={:?} pos={:?}",
            bale.position.x,
            bale.velocity,
            bale.angular_velocity,
            bale.position
        );
        assert!(
            bale.angular_velocity.z.abs() > 0.3,
            "rolling cylinder should gain angular velocity around Z, got {:?}",
            bale.angular_velocity
        );
    }

    #[test]
    fn prop_transform_applies_delta_from_rest_rotation() {
        let rest_rot = Quat::from_rotation_y(0.75);
        let mut body = DynamicBody::new(
            vec3(10.0, 1.0, 5.0),
            rest_rot,
            BodyShape::Box {
                half_extents: vec3(0.9, 0.35, 0.5),
            },
            180.0,
            0.78,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        assert!(body.prop_transform(1.0).is_none());
        body.wake();
        let t = body.prop_transform(1.0).unwrap();
        assert!(
            t.axes.x_axis.abs_diff_eq(Vec3::X, 1e-4)
                && t.axes.y_axis.abs_diff_eq(Vec3::Y, 1e-4)
                && t.axes.z_axis.abs_diff_eq(Vec3::Z, 1e-4),
            "delta rotation at rest must be identity, got {:?}",
            t.axes
        );
    }

    #[test]
    fn compliant_straw_bale_compresses_softly_with_low_bounce() {
        let terrain = flat_terrain();
        let axles = test_axles();
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.0, 0.0, -3.0), 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, 14.0), axles);
        let mut bale = DynamicBody::new(
            vec3(0.0, 0.35, 0.0),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.9, 0.35, 0.6),
            },
            180.0,
            0.78,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        let bmin = vec3(-0.82, -0.25, -1.75);
        let bmax = vec3(0.82, 0.95, 1.75);
        let mut hit_ticks = 0u32;
        let mut max_squash = 0.0_f32;
        for _ in 0..80 {
            car.position += car.velocity * STEP;
            let car_pose = car.pose();
            if let Some(hit) = collide_car_chassis(&mut bale, &mut car, car_pose, axles, bmin, bmax, &terrain, STEP) {
                assert!(hit.compliant);
                hit_ticks += 1;
                max_squash = max_squash.max(bale.squash_amount);
            }
            step_body(&mut bale, &terrain, None, STEP);
        }
        assert!(hit_ticks >= 3, "compliant bale contact should span multiple 120 Hz ticks, got {hit_ticks}");
        assert!(max_squash > 0.02, "bale should visually compress on impact, got {max_squash:.4}");
        assert!(bale.position.z > 0.5, "bale should be pushed forward, got z={:.2}", bale.position.z);
        assert!(car.velocity.z < 13.4, "180 kg bale should noticeably slow the car, got v_z={:.2}", car.velocity.z);
    }

    #[test]
    fn car_wake_wakes_and_slides_light_hood_without_catapulting() {
        let axles = test_axles();
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.0, 0.0, 0.0), 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, 28.0), axles); // ~100 km/h
        let mut hood = DynamicBody::new(
            vec3(1.6, 0.06, -1.2),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.7, 0.05, 0.55),
            },
            14.0,
            0.52,
            0.22,
            1.45,
            None,
        );
        assert!(hood.sleeping);
        let mut woke = false;
        for _ in 0..20 {
            if apply_car_wake(&mut hood, &car, car.pose(), STEP) {
                woke = true;
            }
            car.position += car.velocity * STEP;
        }
        assert!(woke && !hood.sleeping, "passing car at 100 km/h should wake nearby light hood");
        assert!(
            hood.velocity.length() > 0.05 && hood.velocity.length() < 15.0,
            "wake impulse should move hood realistically without catapulting: {:?}",
            hood.velocity
        );
    }

    #[test]
    fn stacked_straw_bales_collapse_when_bottom_bale_is_pushed() {
        let terrain = flat_terrain();
        let mut bottom = DynamicBody::new(
            vec3(0.0, 0.35, 0.0),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.9, 0.35, 0.6),
            },
            180.0,
            0.78,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        let mut top = DynamicBody::new(
            vec3(0.0, 1.01, 0.0), // Slight -4 cm CMR2 overlap!
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.9, 0.35, 0.6),
            },
            180.0,
            0.78,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        // Push bottom bale out quickly
        bottom.wake();
        bottom.velocity = vec3(0.0, 0.0, 6.0);
        let mut wake_top = false;
        wake_supported_neighbors(
            0,
            &bottom,
            &[0, 1],
            |i| if i == 1 { Some((top.position, top.bounding_radius, top.sleeping)) } else { None },
            |i| if i == 1 { wake_top = true; },
        );
        assert!(wake_top, "moving bottom bale must wake stacked upper bale");
        top.wake();
        for _ in 0..120 {
            resolve_body_pair(&mut bottom, &mut top, STEP);
            step_body(&mut bottom, &terrain, None, STEP);
            step_body(&mut top, &terrain, None, STEP);
        }
        assert!(
            top.position.y < 0.75,
            "upper bale should fall down after lower bale is pushed out, got y={:.3}",
            top.position.y
        );
        assert!(
            top.velocity.length() < 8.0,
            "overlapping stack must never explode: v={:?}",
            top.velocity
        );
    }

    #[test]
    fn flat_hood_under_chassis_is_not_crushed_down_into_ground() {
        let terrain = flat_terrain();
        let axles = test_axles();
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.0, 0.0, 0.0), 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, 12.0), axles);
        let mut hood = DynamicBody::new(
            vec3(0.0, 0.05, 1.5),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.7, 0.05, 0.5),
            },
            14.0,
            0.52,
            0.22,
            1.45,
            None,
        );
        // Set car slightly compressed over the flat hood lying on the asphalt (y=0.05)
        car.position.y = 0.30;
        let car_pose = car.pose();
        let hit = collide_car_chassis(
            &mut hood,
            &mut car,
            car_pose,
            axles,
            vec3(-0.82, -0.25, -1.75),
            vec3(0.82, 0.95, 1.75),
            &terrain,
            STEP,
        );
        assert!(hit.is_some());
        assert!(
            hit.unwrap().world_normal.y >= -0.01,
            "flat hood on ground must never be pushed straight down into -Y: {:?}",
            hit.unwrap().world_normal
        );
        assert!(hood.position.y >= 0.04, "hood must stay above ground, got y={:.3}", hood.position.y);
    }

    #[test]
    fn wheels_skip_hay_bales_and_only_interact_with_light_low_debris() {
        let axles = test_axles();
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.0, 0.0, 0.0), 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, 16.0), axles);
        let car_pose = car.pose();

        let mut bale = DynamicBody::new(
            vec3(0.76, 0.30, 1.16),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.6, 0.30, 0.5),
            },
            180.0,
            0.88,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        assert!(
            collide_car_wheels(&mut bale, &mut car, car_pose, axles, STEP * 0.5).is_none(),
            "wheels must never apply vertical pop impulses to hay bales"
        );

        let mut hood = DynamicBody::new(
            vec3(0.76, 0.06, 1.16),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.6, 0.05, 0.5),
            },
            14.0,
            0.52,
            0.22,
            1.45,
            None,
        );
        assert!(
            collide_car_wheels(&mut hood, &mut car, car_pose, axles, STEP * 0.5).is_some(),
            "wheels must still interact with low flat detached debris"
        );
    }

    #[test]
    fn tick_start_sync_interpolates_position_and_squash_smoothly() {
        let terrain = flat_terrain();
        let axles = test_axles();
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.0, 0.0, -2.1), 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, 18.0), axles);
        let mut bale = DynamicBody::new(
            vec3(0.0, 0.35, 0.0),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.9, 0.35, 0.6),
            },
            180.0,
            0.88,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        bale.wake();
        bale.sync_previous();
        let start_pos = bale.position;
        let car_pose = car.pose();
        let bmin = vec3(-0.82, -0.25, -1.75);
        let bmax = vec3(0.82, 0.95, 1.75);
        let hit = collide_car_chassis(&mut bale, &mut car, car_pose, axles, bmin, bmax, &terrain, STEP * 0.5);
        assert!(hit.is_some());
        step_body(&mut bale, &terrain, None, STEP * 0.5);
        let t0 = bale.prop_transform(0.0).unwrap();
        let t_mid = bale.prop_transform(0.5).unwrap();
        let t1 = bale.prop_transform(1.0).unwrap();
        assert!(
            t0.position.abs_diff_eq(start_pos, 1e-4),
            "previous_position must stay at tick start, not overwritten by collision: t0={:?}, start={:?}",
            t0.position,
            start_pos
        );
        assert!(t1.position.z > t_mid.position.z && t_mid.position.z >= t0.position.z);
        assert!(bale.squash_amount > bale.previous_squash);
    }

    #[test]
    fn compliant_straw_impact_keeps_car_upright_and_low_vertical_velocity() {
        let terrain = flat_terrain();
        let axles = test_axles();
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let mut car = Car::at_start(vec3(0.45, 0.0, -3.0), 0.0, ground, axles);
        car.set_rolling_velocity(vec2(0.0, 19.4), axles); // ~70 km/h glancing corner hit
        let mut bale = DynamicBody::new(
            vec3(0.0, 0.35, 0.0),
            Quat::IDENTITY,
            BodyShape::Box {
                half_extents: vec3(0.9, 0.35, 0.6),
            },
            180.0,
            0.88,
            0.05,
            1.2,
            Some(CompliantSpec::STRAW),
        );
        let bmin = vec3(-0.82, -0.25, -1.75);
        let bmax = vec3(0.82, 0.95, 1.75);
        let mut max_vy = 0.0_f32;
        let mut max_rp = 0.0_f32;
        let sub_dt = STEP * 0.5;
        for _ in 0..160 {
            car.position += car.velocity * sub_dt;
            let car_pose = car.pose();
            collide_car_chassis(&mut bale, &mut car, car_pose, axles, bmin, bmax, &terrain, sub_dt);
            step_body(&mut bale, &terrain, None, sub_dt);
            max_vy = max_vy.max(car.velocity.y.abs());
            max_rp = max_rp.max(car.angular_speed.x.abs()).max(car.angular_speed.z.abs());
        }
        assert!(max_vy < 0.8, "car vertical jump too high on glancing straw hit: max_vy={max_vy:.3}");
        assert!(max_rp < 1.2, "car roll/pitch rate too violent on glancing straw hit: max_rp={max_rp:.3}");
    }
}
