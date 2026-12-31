use glam::*;

use super::{
    dynamic_body::{
        BodyShape, DynamicBody, SpatialGrid2D, apply_car_wake, collide_car_chassis,
        collide_car_wheels, resolve_body_pair, step_body, wake_supported_neighbors,
    },
    obstacles::{BillboardBasis, CarCollider, CarPose, NearbyObstacles, Obstacles},
    physics::{Car, STEP},
    poles::Pole,
    stage_model::{DynamicPropSpec, PropAnchorMode, PropMaterial},
    suspension::Axles,
    terrain::Terrain,
};

// Roadside warning & chevron sign posts (`tsn_*`, `sgn_chv*`, `sgn_bs1a`): EN 12767 Annex K
// galvanized steel tube (Ø60–76 mm S235JR, plastic hinge M_p * pi/2 ≈ 3.8 kJ) + plate.
const FOLDING_SIGN_MASS_KG: f32 = 14.0;
const FOLDING_SIGN_YIELD_J: f32 = 3_800.0;
const FOLDING_SIGN_CAR_SHARE: f32 = 0.35;

// Approximate car chassis AABB for prop-to-car rigid/compliant interactions.
const CAR_BODY_MIN: Vec3 = vec3(-0.84, -0.24, -1.88);
const CAR_BODY_MAX: Vec3 = vec3(0.84, 0.96, 1.88);

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PropResistance {
    pub mass_kg: f32,
    pub yield_energy_j: f32,
    pub car_share: f32,
    pub drag_scale: f32,
}

impl PropResistance {
    pub const METAL_SIGN: Self = Self {
        mass_kg: FOLDING_SIGN_MASS_KG,
        yield_energy_j: FOLDING_SIGN_YIELD_J,
        car_share: FOLDING_SIGN_CAR_SHARE,
        drag_scale: 1.0,
    };

    pub const SHRUB: Self = Self {
        mass_kg: 4.0,
        yield_energy_j: 200.0,
        car_share: 0.0,
        drag_scale: 1.0,
    };
}

fn prop_car_energy_j(
    car_mass_kg: f32,
    speed_mps: f32,
    prop_mass_kg: f32,
    yield_energy_j: f32,
    car_share: f32,
) -> f32 {
    if speed_mps <= 0.0 || car_mass_kg <= 0.0 {
        return 0.0;
    }
    let reduced_mass = (car_mass_kg * prop_mass_kg) / (car_mass_kg + prop_mass_kg);
    let inertial_j = 0.5 * reduced_mass * speed_mps * speed_mps;
    let car_ke = 0.5 * car_mass_kg * speed_mps * speed_mps;
    (inertial_j + yield_energy_j).min(car_ke) * car_share
}

#[derive(Clone, Copy, Debug)]
pub(super) struct PropFxEvent {
    pub position: Vec3,
    pub normal: Vec3,
    pub velocity: Vec3,
    pub intensity: f32,
    pub straw: bool,
    pub color: Option<crate::gfx::Color>,
}

pub(super) struct Prop {
    origin: Vec3,
    shape: Shape,
    motion: Option<Motion>,
}

enum Shape {
    Folding {
        height: f32,
        billboard: bool,
        resistance: PropResistance,
    },
    Dynamic(DynamicProp),
    UtilityPole(Pole),
}

pub(super) struct DynamicProp {
    pub body: DynamicBody,
    pub material: PropMaterial,
    pub anchor: PropAnchorMode,
    pub anchored: bool,
    pub micro_flex: Vec3,
    pub fx_cooldown: f32,
    pub color_srgb: Option<crate::gfx::Color>,
}

impl DynamicProp {
    fn from_spec(spec: DynamicPropSpec) -> Self {
        let anchored = !matches!(spec.anchor, PropAnchorMode::Mobile);
        let body = DynamicBody::new(
            spec.origin,
            spec.rotation,
            spec.shape,
            spec.mass_kg,
            spec.friction,
            spec.restitution,
            spec.aero_area_cd,
            spec.compliant,
        );
        Self {
            body,
            material: spec.material,
            anchor: spec.anchor,
            anchored,
            micro_flex: Vec3::ZERO,
            fx_cooldown: 0.0,
            color_srgb: spec.color_srgb,
        }
    }

    fn reset(&mut self) {
        self.body.reset();
        self.anchored = !matches!(self.anchor, PropAnchorMode::Mobile);
        self.micro_flex = Vec3::ZERO;
        self.fx_cooldown = 0.0;
    }

    fn transform(&self, fraction: f32) -> Option<PropTransform> {
        if self.anchored && self.micro_flex.length_squared() > 1e-6 {
            let axis = self.micro_flex.normalize();
            let angle = self.micro_flex.length();
            let half_h = match self.body.shape {
                BodyShape::Box { half_extents } => half_extents.y,
                BodyShape::Cylinder { half_height, .. } => half_height,
            };
            let foot = self.body.rest_origin - Vec3::Y * half_h;
            return Some(PropTransform {
                origin: foot,
                position: foot,
                axes: Mat3::from_quat(Quat::from_axis_angle(axis, angle)),
                detached: false,
            });
        }
        self.body.prop_transform(fraction)
    }
}

enum Motion {
    Bending {
        right: Vec3,
        direction: Vec3,
        slope: f32,
        progress: f32,
        previous_progress: f32,
        duration: f32,
    },
}

#[derive(Clone, Copy)]
pub(super) struct PropTransform {
    pub origin: Vec3,
    pub position: Vec3,
    pub axes: Mat3,
    pub detached: bool,
}

#[derive(Clone, Copy)]
pub(super) enum PropStrike {
    FoldingOrFlying {
        id: usize,
        point: Vec3,
        direction: Vec3,
        speed: f32,
        billboard: BillboardBasis,
    },
    Pole {
        id: usize,
        direction: Vec3,
        impulse: f32,
    },
    DynamicKick {
        id: usize,
        point: Vec3,
        linear_impulse: Vec3,
        angular_impulse: Vec3,
        break_anchor: bool,
    },
}

pub(super) fn replay_props(props: &mut [Prop], strikes: &[PropStrike], terrain: &Terrain) {
    replay_props_in_world(props, strikes, terrain, None);
}

// Run dynamic rigid/compliant bodies at 240 Hz (2 sub-steps per 120 Hz physics tick)
// while keeping the global car/suspension/replay clock at `STEP` (120 Hz).
const DYN_SUB_STEPS: usize = 2;

fn lerp_car_pose(a: CarPose, b: CarPose, t: f32) -> CarPose {
    CarPose {
        position: a.position.lerp(b.position, t),
        rotation: a.rotation.slerp(b.rotation, t).normalize(),
        wheels: b.wheels,
    }
}

pub(super) fn replay_props_in_world(
    props: &mut [Prop],
    strikes: &[PropStrike],
    terrain: &Terrain,
    obstacles: Option<NearbyObstacles<'_>>,
) {
    for prop in props.iter_mut() {
        if let Shape::Dynamic(d) = &mut prop.shape {
            d.body.sync_previous();
        }
    }
    for &strike in strikes {
        match strike {
            PropStrike::FoldingOrFlying {
                id,
                point,
                direction,
                speed,
                billboard,
            } => {
                props[id].strike(point, direction, speed, billboard, terrain);
            }
            PropStrike::Pole {
                id,
                direction,
                impulse,
            } => {
                let Shape::UtilityPole(pole) = &mut props[id].shape else {
                    unreachable!("replay pole strike targets a different prop shape");
                };
                pole.strike(direction, impulse, terrain);
            }
            PropStrike::DynamicKick {
                id,
                point,
                linear_impulse,
                angular_impulse,
                break_anchor,
            } => {
                if let Shape::Dynamic(dyn_prop) = &mut props[id].shape {
                    if break_anchor {
                        dyn_prop.anchored = false;
                        dyn_prop.micro_flex = Vec3::ZERO;
                    }
                    dyn_prop.body.wake();
                    dyn_prop.body.apply_impulse_at(linear_impulse, point);
                    dyn_prop.body.angular_velocity += dyn_prop.body.inv_inertia_world(angular_impulse);
                }
            }
        }
    }
    for prop in props.iter_mut() {
        match &mut prop.shape {
            Shape::Dynamic(d) => {
                d.fx_cooldown = (d.fx_cooldown - STEP).max(0.0);
                if d.micro_flex.length_squared() > 1e-6 {
                    d.micro_flex *= (-STEP / 0.16).exp();
                } else {
                    d.micro_flex = Vec3::ZERO;
                }
            }
            _ => prop.step(terrain),
        }
    }
    let sub_dt = STEP / DYN_SUB_STEPS as f32;
    for _ in 0..DYN_SUB_STEPS {
        let mut awake_ids = Vec::new();
        for (id, prop) in props.iter().enumerate() {
            if let Shape::Dynamic(d) = &prop.shape
                && !d.anchored
                && !d.body.sleeping
            {
                awake_ids.push(id);
            }
        }
        if awake_ids.is_empty() {
            break;
        }
        step_dynamic_bodies_and_pairs(props, &awake_ids, terrain, obstacles, sub_dt);
    }
}

fn step_dynamic_bodies_and_pairs(
    props: &mut [Prop],
    initial_awake: &[usize],
    terrain: &Terrain,
    obstacles: Option<NearbyObstacles<'_>>,
    dt: f32,
) {
    let mut grid = SpatialGrid2D::default();
    let mut dyn_ids = Vec::new();
    for (id, prop) in props.iter().enumerate() {
        if let Shape::Dynamic(d) = &prop.shape {
            dyn_ids.push(id);
            grid.insert(id, d.body.position, d.body.bounding_radius);
        }
    }

    let mut neighbors = Vec::new();
    let mut to_wake = Vec::new();
    for &id in initial_awake {
        let Shape::Dynamic(d) = &props[id].shape else {
            continue;
        };
        if d.anchored {
            continue;
        }
        grid.query(d.body.position, d.body.bounding_radius + 3.0, &mut neighbors);
        wake_supported_neighbors(
            id,
            &d.body,
            &neighbors,
            |other| match &props[other].shape {
                Shape::Dynamic(od) if !od.anchored => {
                    Some((od.body.position, od.body.bounding_radius, od.body.sleeping))
                }
                _ => None,
            },
            |other| to_wake.push(other),
        );
    }
    for id in to_wake {
        if let Shape::Dynamic(d) = &mut props[id].shape {
            d.body.wake();
        }
    }

    let mut active_ids = Vec::new();
    for &id in &dyn_ids {
        if let Shape::Dynamic(d) = &mut props[id].shape
            && !d.anchored
            && !d.body.sleeping
        {
            step_body(&mut d.body, terrain, obstacles, dt);
            active_ids.push(id);
        }
    }

    // Resolve body-to-body pairs (stacks, collisions, knocked-over piles)
    for &id_a in &active_ids {
        let (pos_a, rad_a) = match &props[id_a].shape {
            Shape::Dynamic(d) => (d.body.position, d.body.bounding_radius),
            _ => continue,
        };
        grid.query(pos_a, rad_a + 3.0, &mut neighbors);
        for &id_b in &neighbors {
            if id_b == id_a {
                continue;
            }
            let valid_b = matches!(&props[id_b].shape, Shape::Dynamic(d) if !d.anchored);
            if !valid_b {
                continue;
            }
            let (low, high) = if id_a < id_b { (id_a, id_b) } else { (id_b, id_a) };
            // Avoid double-solving awake-awake pairs
            if id_b < id_a
                && matches!(&props[id_b].shape, Shape::Dynamic(d) if !d.body.sleeping)
            {
                continue;
            }
            let (left, right) = props.split_at_mut(high);
            if let (Shape::Dynamic(da), Shape::Dynamic(db)) =
                (&mut left[low].shape, &mut right[0].shape)
            {
                let _ = resolve_body_pair(&mut da.body, &mut db.body, dt);
            }
        }
    }
}

impl Prop {
    pub fn shrub(origin: Vec3, height: f32) -> Self {
        Self {
            origin,
            shape: Shape::Folding {
                height,
                billboard: true,
                resistance: PropResistance::SHRUB,
            },
            motion: None,
        }
    }

    pub fn folding_sign(origin: Vec3, height: f32) -> Self {
        Self {
            origin,
            shape: Shape::Folding {
                height,
                billboard: false,
                resistance: PropResistance::METAL_SIGN,
            },
            motion: None,
        }
    }

    pub fn dynamic(spec: DynamicPropSpec) -> Self {
        Self {
            origin: spec.origin,
            shape: Shape::Dynamic(DynamicProp::from_spec(spec)),
            motion: None,
        }
    }

    pub fn sign(triangles: impl Iterator<Item = [Vec3; 3]>) -> Self {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for point in triangles.flatten() {
            min = min.min(point);
            max = max.max(point);
        }
        let origin = (min + max) * 0.5;
        let half = ((max - min) * 0.5).max(vec3(0.06, 0.08, 0.06));
        Self::dynamic(DynamicPropSpec {
            origin,
            rotation: Quat::IDENTITY,
            shape: BodyShape::Box { half_extents: half },
            mass_kg: 3.5,
            friction: 0.52,
            restitution: 0.22,
            aero_area_cd: 0.85,
            compliant: None,
            material: PropMaterial::SheetMetal,
            anchor: PropAnchorMode::Breakaway {
                break_impulse: 55.0,
                break_energy_j: 120.0,
                flex_max_rad: 0.12,
            },
            color_srgb: None,
        })
    }

    pub fn utility_pole(pole: Pole) -> Self {
        Self {
            origin: pole.foot,
            shape: Shape::UtilityPole(pole),
            motion: None,
        }
    }

    #[cfg(all(test, windows))]
    pub fn pole_foot(&self) -> Option<Vec3> {
        match &self.shape {
            Shape::UtilityPole(pole) => Some(pole.foot),
            _ => None,
        }
    }

    #[cfg(all(test, windows))]
    pub fn material(&self) -> Option<PropMaterial> {
        match &self.shape {
            Shape::Dynamic(d) => Some(d.material),
            _ => None,
        }
    }

    #[cfg(all(test, windows))]
    pub fn is_anchored(&self) -> Option<bool> {
        match &self.shape {
            Shape::Dynamic(d) => Some(d.anchored),
            _ => None,
        }
    }

    #[cfg(all(test, windows))]
    pub fn dynamic_body(&self) -> Option<&DynamicBody> {
        match &self.shape {
            Shape::Dynamic(d) => Some(&d.body),
            _ => None,
        }
    }

    #[cfg(all(test, windows))]
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    pub fn reset(&mut self) {
        match &mut self.shape {
            Shape::UtilityPole(pole) => pole.reset(),
            Shape::Dynamic(d) => d.reset(),
            Shape::Folding { .. } => {}
        }
        self.motion = None;
    }

    fn strike(
        &mut self,
        point: Vec3,
        direction: Vec3,
        speed: f32,
        billboard: BillboardBasis,
        terrain: &Terrain,
    ) -> f32 {
        match &mut self.shape {
            Shape::Folding {
                height,
                billboard: is_shrub,
                resistance,
            } => {
                let sideways = Vec3::Y.cross(direction);
                let right = if sideways.dot(billboard.right()) >= 0.0 {
                    sideways
                } else {
                    -sideways
                };
                let foot = self.origin;
                let reach = *height * 0.85;
                let end = foot + direction * reach;
                let slope = terrain
                    .ground(foot.xz(), foot.y)
                    .zip(terrain.ground(end.xz(), foot.y))
                    .map_or(0.0, |(base, tip)| (tip.height - base.height) / reach)
                    .clamp(-0.65, 0.65);
                self.motion = Some(Motion::Bending {
                    right,
                    direction,
                    slope,
                    progress: 0.0,
                    previous_progress: 0.0,
                    duration: (0.32 - 0.009 * speed).clamp(0.12, 0.32),
                });
                if *is_shrub {
                    (speed * 0.11).min(1.9) * resistance.drag_scale
                } else {
                    (speed * 0.25).min(4.4) * resistance.drag_scale
                }
            }
            Shape::Dynamic(d) => {
                d.anchored = false;
                d.micro_flex = Vec3::ZERO;
                d.body.wake();
                let launch = direction * (speed * 0.78).clamp(0.8, 22.0);
                let vel = launch + Vec3::Y * (0.95 + 0.14 * speed).min(4.6);
                d.body.velocity = vel;
                let arm = point - d.body.position;
                let mut spin = arm.cross(launch) * 3.0 + Vec3::Y.cross(direction) * (1.2 + speed * 0.08);
                spin = spin.clamp_length_max(18.0);
                d.body.angular_velocity = spin;
                (speed * 0.025).min(0.6)
            }
            Shape::UtilityPole(_) => unreachable!(),
        }
    }

    fn step(&mut self, terrain: &Terrain) {
        match (&mut self.shape, &mut self.motion) {
            (Shape::UtilityPole(pole), _) => pole.step(terrain),
            (
                Shape::Folding { .. },
                Some(Motion::Bending {
                    progress,
                    previous_progress,
                    duration,
                    ..
                }),
            ) => {
                *previous_progress = *progress;
                *progress = (*progress + STEP / *duration).min(1.0);
            }
            (Shape::Dynamic(d), _) => {
                d.body.sync_previous();
                let sub_dt = STEP / DYN_SUB_STEPS as f32;
                for _ in 0..DYN_SUB_STEPS {
                    step_body(&mut d.body, terrain, None, sub_dt);
                }
            }
            _ => {}
        }
    }

    fn flattened_contact(&self, pose: CarPose, axles: Axles, terrain: &Terrain) -> Option<Vec3> {
        let (start, delta, follows_ground) = match &self.shape {
            Shape::UtilityPole(pole) => {
                let (start, delta) = pole.fallen_segment()?;
                (start, delta, false)
            }
            Shape::Folding { height, .. } => {
                let Some(Motion::Bending {
                    direction,
                    progress,
                    slope,
                    ..
                }) = &self.motion
                else {
                    return None;
                };
                if *progress < 1.0 {
                    return None;
                }
                (
                    self.origin + Vec3::Y * 0.08,
                    (*direction + Vec3::Y * *slope) * (*height * 0.93),
                    true,
                )
            }
            Shape::Dynamic(_) => return None,
        };
        if start.xz().distance_squared(pose.position.xz()) > (delta.length() + 3.0).powi(2) {
            return None;
        }
        let inverse = pose.rotation.conjugate();
        let local = inverse * (start - pose.position);
        let along = inverse * delta;

        // Clip the laid stem or post to the footprint between the outsides of
        // the wheels. Use the actual overlap as the lever arm on the chassis.
        let sides = axles.half_track + 0.13;
        let mut entry = 0.0_f32;
        let mut exit = 1.0_f32;
        for (origin, span, min, max) in [
            (local.x, along.x, -sides, sides),
            (
                local.z,
                along.z,
                axles.axle_z[1] - 0.25,
                axles.axle_z[0] + 0.25,
            ),
        ] {
            if span.abs() < 0.0001 {
                if origin < min || origin > max {
                    return None;
                }
            } else {
                let a = (min - origin) / span;
                let b = (max - origin) / span;
                entry = entry.max(a.min(b));
                exit = exit.min(a.max(b));
            }
        }
        if entry >= exit {
            return None;
        }
        let point = start + delta * (0.5 * (entry + exit));
        let point = if follows_ground {
            point.with_y(terrain.ground(point.xz(), point.y)?.height + 0.10)
        } else {
            point
        };
        let underside = (inverse * (point - pose.position)).y - axles.underbody[1].y;
        (-0.30..0.24).contains(&underside).then_some(point)
    }

    pub fn transform(&self, billboard: BillboardBasis, fraction: f32) -> Option<PropTransform> {
        match &self.shape {
            Shape::UtilityPole(pole) => return pole.transform(fraction),
            Shape::Dynamic(d) => return d.transform(fraction),
            Shape::Folding { .. } => {}
        }
        let (position, axes) = match self.motion.as_ref()? {
            Motion::Bending {
                right,
                direction,
                slope,
                progress,
                previous_progress,
                ..
            } => {
                let progress = previous_progress + (progress - previous_progress) * fraction;
                let blend = progress * progress * (3.0 - 2.0 * progress);
                let axes = if matches!(
                    self.shape,
                    Shape::Folding {
                        billboard: true,
                        ..
                    }
                ) {
                    // Let the living foliage retain a little rise after flattening.
                    let up = Vec3::Y.lerp(*direction + Vec3::Y * (*slope + 0.17), blend * 0.93);
                    let width = billboard.right().lerp(*right, blend);
                    let width = (width - up * width.dot(up) / up.length_squared())
                        .try_normalize()
                        .unwrap_or(*right);
                    Mat3::from_cols(width, up, width.cross(up))
                } else {
                    // Preserve the sign's proportions and its original plane as it tips.
                    let angle = blend * (std::f32::consts::FRAC_PI_2 - (*slope + 0.06).atan());
                    Mat3::from_quat(Quat::from_axis_angle(Vec3::Y.cross(*direction), angle))
                };
                (self.origin, axes)
            }
        };
        Some(PropTransform {
            origin: self.origin,
            position,
            axes,
            detached: false,
        })
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn step_props(
    props: &mut [Prop],
    obstacles: &Obstacles,
    collider: &CarCollider,
    terrain: &Terrain,
    billboard: BillboardBasis,
    previous_pose: CarPose,
    car: &mut Car,
    axles: Axles,
    mut strikes: Option<&mut Vec<PropStrike>>,
) -> Vec<PropFxEvent> {
    let mut fx_events = Vec::new();
    // Snapshot previous dynamic body poses ONCE at tick start, before any anchored strike,
    // car collision, pair solver, or 240 Hz sub-step, so 100% of frame motion interpolates cleanly.
    for prop in props.iter_mut() {
        if let Shape::Dynamic(d) = &mut prop.shape {
            d.body.sync_previous();
        }
    }
    let initial_travel = car.position - previous_pose.position;
    if initial_travel != Vec3::ZERO || car.angular_speed != Vec3::ZERO {
        let pole_pose = |id: usize| match &props[id].shape {
            Shape::UtilityPole(pole) if pole.intact() => Some(pole.transform(1.0)),
            _ => None,
        };
        if let Some((id, impact)) = obstacles
            .hit_pole(collider, previous_pose, initial_travel, pole_pose)
            .or_else(|| obstacles.hit_pole(collider, car.pose(), Vec3::ZERO, pole_pose))
            && let Shape::UtilityPole(pole) = &mut props[id].shape
        {
            let strike = pole.collide(car, axles, impact, initial_travel, terrain);
            if let (Some((direction, impulse)), Some(strikes)) = (strike, strikes.as_deref_mut()) {
                strikes.push(PropStrike::Pole {
                    id,
                    direction,
                    impulse,
                });
            }
        }
    }

    let travel = car.position - previous_pose.position;
    let flat = travel.with_y(0.0);
    let direction = flat
        .try_normalize()
        .unwrap_or_else(|| vec3(car.forward().x, 0.0, car.forward().y));
    let speed = (flat.length() / STEP).max(car.velocity.length());
    let pose = car.pose();
    let mut flying_drag = 0.0;

    // 1. Folding props (shrubs, metal warning/chevron signs) & ANCHORED dynamic props
    if travel != Vec3::ZERO || car.angular_speed != Vec3::ZERO {
        let mut handled_anchored = Vec::new();
        while let Some((id, impact)) = obstacles
            .hit_prop_impact(collider, previous_pose, travel, |id| match &props[id].shape {
                Shape::Folding { .. } => props[id].motion.is_none(),
                Shape::Dynamic(d) => d.anchored && !handled_anchored.contains(&id),
                Shape::UtilityPole(_) => false,
            })
            .or_else(|| {
                obstacles.hit_prop_impact(collider, car.pose(), Vec3::ZERO, |id| {
                    match &props[id].shape {
                        Shape::Folding { .. } => props[id].motion.is_none(),
                        Shape::Dynamic(d) => d.anchored && !handled_anchored.contains(&id),
                        Shape::UtilityPole(_) => false,
                    }
                })
            })
        {
            let point = impact.point;
            match &mut props[id].shape {
                Shape::Folding {
                    billboard: is_shrub,
                    resistance,
                    ..
                } => {
                    let is_shrub = *is_shrub;
                    let resistance = *resistance;
                    let loss = props[id].strike(point, direction, speed, billboard, terrain);
                    if let Some(strikes) = strikes.as_deref_mut() {
                        strikes.push(PropStrike::FoldingOrFlying {
                            id,
                            point,
                            direction,
                            speed,
                            billboard,
                        });
                    }
                    apply_drag_at(car, pose, axles, point, loss);
                    if !is_shrub {
                        let local_x = (pose.rotation.conjugate() * (point - pose.position)).x;
                        let energy_j = prop_car_energy_j(
                            axles.chassis.mass_kg,
                            speed,
                            resistance.mass_kg,
                            resistance.yield_energy_j,
                            resistance.car_share,
                        );
                        car.impacts
                            .sign
                            .record_with_energy(speed, energy_j, local_x, point, -direction);
                    }
                }
                Shape::Dynamic(d) => {
                    handled_anchored.push(id);
                    let normal = impact.response_normal.normalize_or_zero();
                    let rotation = pose.rotation;
                    let center = car.position - travel * (1.0 - impact.time) + rotation * axles.center_of_mass;
                    let arm = point - center;
                    let approach = -(car.velocity + (rotation * car.angular_speed).cross(arm))
                        .dot(normal)
                        .min(0.0);
                    let eff_speed = approach.max(speed * 0.6);
                    let chassis = axles.chassis;
                    let inv_mass_at = chassis.inverse_mass_at(rotation, arm, normal);
                    let raw_impulse = if inv_mass_at > 1e-6 {
                        eff_speed / inv_mass_at
                    } else {
                        0.0
                    };
                    match d.anchor {
                        PropAnchorMode::Breakaway {
                            break_impulse,
                            break_energy_j,
                            flex_max_rad,
                        } => {
                            let local_x = (pose.rotation.conjugate() * (point - pose.position)).x;
                            if d.material == PropMaterial::Plastic
                                && speed < 2.8
                                && raw_impulse < break_impulse * 0.75
                            {
                                // Elastic micro-flex at very low parking speed (< 10 km/h)
                                let axis = Vec3::Y.cross(direction).normalize_or_zero();
                                d.micro_flex = axis * (flex_max_rad * (speed / 2.8).clamp(0.15, 1.0));
                                apply_drag_at(car, pose, axles, point, (speed * 0.04).min(0.12));
                                car.impacts.sign.record_with_energy(
                                    speed.max(0.8),
                                    (break_energy_j * 0.15).min(25.0),
                                    local_x,
                                    point,
                                    -direction,
                                );
                            } else {
                                // Clean snap at base -> free 6-DOF persistent dynamic body!
                                d.anchored = false;
                                d.micro_flex = Vec3::ZERO;
                                d.body.wake();
                                let hit_dir = direction;
                                let launch_speed = (speed * 0.86 + 1.2).clamp(1.5, 24.0);
                                let lin_vel = hit_dir * launch_speed + Vec3::Y * (1.2 + 0.16 * speed).min(5.2);
                                let lin_imp = lin_vel * d.body.mass_kg;
                                d.body.velocity = lin_vel;
                                let spin = ((point - d.body.position).cross(hit_dir * launch_speed) * 3.2
                                    + Vec3::Y.cross(hit_dir) * (2.5 + speed * 0.14))
                                    .clamp_length_max(18.0);
                                d.body.angular_velocity = spin;
                                let ang_imp = d.body.rotation * ((d.body.rotation.conjugate() * spin) / d.body.inv_inertia_local);
                                if let Some(strikes) = strikes.as_deref_mut() {
                                    strikes.push(PropStrike::DynamicKick {
                                        id,
                                        point,
                                        linear_impulse: lin_imp,
                                        angular_impulse: ang_imp,
                                        break_anchor: true,
                                    });
                                }
                                let (car_share, drag_loss, is_soft) = match d.material {
                                    PropMaterial::Plastic => (0.12, (speed * 0.015).min(0.25), false),
                                    PropMaterial::SheetMetal => (0.25, (speed * 0.027).min(0.80), false),
                                    _ => (0.45, (speed * 0.09).min(2.2), true),
                                };
                                let energy_j = prop_car_energy_j(
                                    chassis.mass_kg,
                                    speed,
                                    d.body.mass_kg,
                                    break_energy_j,
                                    car_share,
                                );
                                apply_drag_at(car, pose, axles, point, drag_loss);
                                if is_soft {
                                    car.impacts.soft.record_with_energy(
                                        speed.max(1.5),
                                        energy_j,
                                        local_x,
                                        point,
                                        -hit_dir,
                                    );
                                    fx_events.push(PropFxEvent {
                                        position: point,
                                        normal: -hit_dir,
                                        velocity: car.velocity,
                                        intensity: (speed / 12.0).clamp(0.3, 1.4),
                                        straw: false,
                                        color: d.color_srgb,
                                    });
                                } else {
                                    car.impacts.sign.record_with_energy(
                                        speed.max(2.0),
                                        energy_j,
                                        local_x,
                                        point,
                                        -hit_dir,
                                    );
                                    flying_drag += drag_loss * 0.15;
                                }
                            }
                        }
                        PropAnchorMode::AnchoredHeavy {
                            uproot_impulse,
                            uproot_energy_j,
                        } => {
                            let local_x = (rotation.conjugate() * arm).x;
                            // Clamp vertical normal component so low bollards (`pst_1a`, ~0.53 m)
                            // stay hard horizontally without launching the car onto two wheels.
                            let mut normal_dir = if normal.length_squared() > 0.01 {
                                normal
                            } else {
                                -direction
                            };
                            normal_dir.y = normal_dir.y.clamp(-0.10, 0.10);
                            normal_dir = normal_dir.try_normalize().unwrap_or(-direction);
                            let inv_mass_at = chassis.inverse_mass_at(rotation, arm, normal_dir);
                            let approach_n = (-(car.velocity + (rotation * car.angular_speed).cross(arm))
                                .dot(normal_dir))
                            .max(0.0);
                            let impulse_n = if inv_mass_at > 1e-6 {
                                approach_n / inv_mass_at
                            } else {
                                0.0
                            };
                            let apply_bollard_torque = |car: &mut Car, react: Vec3| {
                                let mut local_arm = rotation.conjugate() * arm;
                                local_arm.y *= 0.25;
                                let mod_arm = rotation * local_arm;
                                let mut m_local = rotation.conjugate() * mod_arm.cross(react);
                                m_local.x *= 0.22;
                                m_local.z *= 0.22;
                                m_local.y *= 0.70;
                                car.angular_speed += m_local / Vec3::from_array(chassis.inertia_kg_m2);
                            };
                            let will_uproot = impulse_n >= uproot_impulse;
                            if !will_uproot {
                                // Rigidly stops / deflects the car! Push out along normal so car doesn't tunnel through.
                                let push_out = -(travel.dot(normal_dir) * (1.0 - impact.time)).min(0.0);
                                car.position += normal_dir * (push_out + 0.015);
                                let react_mag = impulse_n * 1.15;
                                let react = normal_dir * react_mag;
                                let dv = chassis.inverse_mass(rotation, react);
                                car.velocity += dv;
                                apply_bollard_torque(car, react);
                                car.scenery_hits = car.scenery_hits.saturating_add(1);
                                let energy_j =
                                    (impulse_n * (approach_n - 0.5 * impulse_n * inv_mass_at))
                                        .max(0.5 * chassis.mass_kg * approach_n * approach_n * 0.5);
                                car.impacts.scenery.record_with_energy(
                                    dv.length().max(approach_n * 0.6),
                                    energy_j,
                                    local_x,
                                    point,
                                    normal_dir,
                                );
                            } else {
                                // Extreme violent crash uproots the concrete bollard!
                                let react = normal_dir * uproot_impulse;
                                let dv = chassis.inverse_mass(rotation, react);
                                car.velocity += dv;
                                apply_bollard_torque(car, react);
                                car.scenery_hits = car.scenery_hits.saturating_add(1);
                                let dissipated_j =
                                    (uproot_impulse * (approach_n - 0.5 * uproot_impulse * inv_mass_at))
                                        .max(uproot_energy_j * 0.65);
                                car.impacts.scenery.record_with_energy(
                                    dv.length().max(4.0),
                                    dissipated_j,
                                    local_x,
                                    point,
                                    normal_dir,
                                );
                                d.anchored = false;
                                d.body.wake();
                                let excess = (impulse_n - uproot_impulse).max(d.body.mass_kg * 3.5);
                                let launch_imp = (-normal_dir * excess + Vec3::Y * (d.body.mass_kg * 2.2))
                                    .clamp_length_max(d.body.mass_kg * 18.0);
                                d.body.apply_impulse_at(launch_imp, point);
                                let ang_imp = (point - d.body.position).cross(launch_imp) * 0.65;
                                d.body.angular_velocity += d.body.inv_inertia_world(ang_imp);
                                if let Some(strikes) = strikes.as_deref_mut() {
                                    strikes.push(PropStrike::DynamicKick {
                                        id,
                                        point,
                                        linear_impulse: launch_imp,
                                        angular_impulse: ang_imp,
                                        break_anchor: true,
                                    });
                                }
                                fx_events.push(PropFxEvent {
                                    position: point,
                                    normal: normal_dir,
                                    velocity: car.velocity,
                                    intensity: 1.5,
                                    straw: false,
                                    color: d.color_srgb,
                                });
                            }
                        }
                        PropAnchorMode::Mobile => {}
                    }
                }
                Shape::UtilityPole(_) => {}
            }
        }
    }

    // 2. FREE Dynamic props (native mobile props like hay bales, drums, tire stacks, crates,
    //    AND every previously broken bollard/sign — always interactive, even while sleeping!)
    //    Stepped at 240 Hz (2 sub-steps per 120 Hz car tick) for smooth compliant contact & stacking.
    let mut any_dyn_prop = false;
    for prop in props.iter_mut() {
        if let Shape::Dynamic(d) = &mut prop.shape {
            any_dyn_prop = true;
            d.fx_cooldown = (d.fx_cooldown - STEP).max(0.0);
            if d.micro_flex.length_squared() > 1e-6 {
                d.micro_flex *= (-STEP / 0.16).exp();
            } else {
                d.micro_flex = Vec3::ZERO;
            }
        }
    }
    if any_dyn_prop {
        let sub_dt = STEP / DYN_SUB_STEPS as f32;
        let car_pose_end = car.pose();
        let nearby_obs = obstacles.at(billboard);
        for sub in 0..DYN_SUB_STEPS {
            let frac = (sub + 1) as f32 / DYN_SUB_STEPS as f32;
            let sub_pose = lerp_car_pose(previous_pose, car_pose_end, frac);
            let mut awake_dyn_ids = Vec::new();
            for (id, prop) in props.iter_mut().enumerate() {
                let Shape::Dynamic(d) = &mut prop.shape else {
                    continue;
                };
                if d.anchored {
                    continue;
                }

                let reach = 4.5 + d.body.bounding_radius;
                if d.body.position.xz().distance_squared(sub_pose.position.xz()) <= reach * reach {
                    // Wake & disturb lightweight debris with aerodynamic wake
                    if apply_car_wake(&mut d.body, car, sub_pose, sub_dt)
                        && let Some(strikes) = strikes.as_deref_mut()
                        && d.body.velocity.length_squared() > 0.25
                    {
                        strikes.push(PropStrike::DynamicKick {
                            id,
                            point: d.body.position,
                            linear_impulse: Vec3::ZERO,
                            angular_impulse: Vec3::ZERO,
                            break_anchor: false,
                        });
                    }

                    // Car chassis <-> DynamicBody (rigid or compliant straw/rubber)
                    if let Some(hit) = collide_car_chassis(
                        &mut d.body,
                        car,
                        sub_pose,
                        axles,
                        CAR_BODY_MIN,
                        CAR_BODY_MAX,
                        terrain,
                        sub_dt,
                    ) {
                        let local_x = hit.local_point.x;
                        match d.material {
                            PropMaterial::Straw => {
                                // Straw absorbs ~80-85% of energy: 0 sparks, tiny dent only at very high speed / heavy round bale
                                let car_e = hit.energy_j * 0.18;
                                let soft_strength = (hit.approach_speed * 0.72 * (d.body.mass_kg / 220.0).clamp(0.6, 2.2))
                                    .max(hit.penetration_m * 14.0);
                                car.impacts.soft.record_with_energy(
                                    soft_strength,
                                    if car_e > 1_800.0 { car_e } else { 0.0 },
                                    local_x,
                                    hit.world_point,
                                    -hit.world_normal,
                                );
                                if d.fx_cooldown <= 0.0 {
                                    d.fx_cooldown = 0.09;
                                    fx_events.push(PropFxEvent {
                                        position: hit.world_point,
                                        normal: -hit.world_normal,
                                        velocity: car.velocity,
                                        intensity: (hit.approach_speed / 10.0).clamp(0.25, 1.8),
                                        straw: true,
                                        color: d.color_srgb,
                                    });
                                }
                            }
                            PropMaterial::Rubber => {
                                let car_e = hit.energy_j * 0.30;
                                car.impacts.soft.record_with_energy(
                                    hit.approach_speed * 0.65,
                                    if car_e > 900.0 { car_e } else { 0.0 },
                                    local_x,
                                    hit.world_point,
                                    -hit.world_normal,
                                );
                                if d.fx_cooldown <= 0.0 && hit.approach_speed > 2.5 {
                                    d.fx_cooldown = 0.12;
                                    fx_events.push(PropFxEvent {
                                        position: hit.world_point,
                                        normal: -hit.world_normal,
                                        velocity: car.velocity,
                                        intensity: (hit.approach_speed / 14.0).clamp(0.2, 1.2),
                                        straw: false,
                                        color: d.color_srgb,
                                    });
                                }
                            }
                            PropMaterial::Wood => {
                                car.impacts.soft.record_with_energy(
                                    hit.approach_speed * 0.85,
                                    hit.energy_j * 0.55,
                                    local_x,
                                    hit.world_point,
                                    -hit.world_normal,
                                );
                                if d.fx_cooldown <= 0.0 && hit.approach_speed > 2.5 {
                                    d.fx_cooldown = 0.12;
                                    fx_events.push(PropFxEvent {
                                        position: hit.world_point,
                                        normal: -hit.world_normal,
                                        velocity: car.velocity,
                                        intensity: (hit.approach_speed / 12.0).clamp(0.2, 1.3),
                                        straw: false,
                                        color: d.color_srgb,
                                    });
                                }
                            }
                            PropMaterial::Plastic => {
                                car.impacts.sign.record_with_energy(
                                    (hit.approach_speed * 0.45).min(6.0),
                                    hit.energy_j.min(180.0),
                                    local_x,
                                    hit.world_point,
                                    -hit.world_normal,
                                );
                            }
                            PropMaterial::SheetMetal | PropMaterial::HollowMetal => {
                                let scale = if d.material == PropMaterial::HollowMetal {
                                    0.60
                                } else {
                                    0.25
                                };
                                car.impacts.sign.record_with_energy(
                                    hit.approach_speed * 0.75,
                                    hit.energy_j * scale,
                                    local_x,
                                    hit.world_point,
                                    -hit.world_normal,
                                );
                            }
                            PropMaterial::Concrete => {
                                car.impacts.scenery.record_with_energy(
                                    hit.approach_speed * 0.90,
                                    hit.energy_j,
                                    local_x,
                                    hit.world_point,
                                    -hit.world_normal,
                                );
                            }
                        }
                        if let Some(strikes) = strikes.as_deref_mut()
                            && hit.linear_impulse_on_body.length_squared() > 1.0
                        {
                            strikes.push(PropStrike::DynamicKick {
                                id,
                                point: hit.world_point,
                                linear_impulse: hit.linear_impulse_on_body,
                                angular_impulse: hit.angular_impulse_on_body,
                                break_anchor: false,
                            });
                        }
                    }

                    // Car wheels <-> Low/light dynamic props resting on road (never hay bales)
                    if let Some(whit) = collide_car_wheels(&mut d.body, car, sub_pose, axles, sub_dt)
                        && let Some(strikes) = strikes.as_deref_mut()
                    {
                        strikes.push(PropStrike::DynamicKick {
                            id,
                            point: whit.world_point,
                            linear_impulse: whit.linear_impulse_on_body,
                            angular_impulse: whit.angular_impulse_on_body,
                            break_anchor: false,
                        });
                    }
                }

                if !d.body.sleeping {
                    awake_dyn_ids.push(id);
                }
            }

            if !awake_dyn_ids.is_empty() {
                step_dynamic_bodies_and_pairs(
                    props,
                    &awake_dyn_ids,
                    terrain,
                    Some(nearby_obs),
                    sub_dt,
                );
            }
        }
    }

    if travel != Vec3::ZERO
        && let Some(point) = obstacles.brush_contact(collider, previous_pose, pose)
    {
        apply_passage_drag(car, pose, axles, point, true);
    }
    for prop in props {
        if matches!(prop.shape, Shape::Dynamic(_)) {
            continue;
        }
        if let Some(point) = prop.flattened_contact(pose, axles, terrain) {
            let vegetation = matches!(
                prop.shape,
                Shape::Folding {
                    billboard: true,
                    ..
                }
            );
            apply_passage_drag(car, pose, axles, point, vegetation);
            if let Shape::UtilityPole(pole) = &mut prop.shape {
                let horiz_speed = car.horizontal_speed();
                if horiz_speed > 2.0 && pole.bump_cooldown <= 0.0 {
                    apply_fallen_pole_bump(car, pose, axles, point, horiz_speed);
                    pole.bump_cooldown = 0.25;
                }
            }
        }
        prop.step(terrain);
    }
    let horiz = car.horizontal_velocity();
    let drag = horiz.clamp_length_max(flying_drag.min(horiz.length() * 0.4));
    car.velocity.x -= drag.x;
    car.velocity.z -= drag.y;
    fx_events
}

fn apply_fallen_pole_bump(
    car: &mut Car,
    pose: CarPose,
    axles: Axles,
    point: Vec3,
    horiz_speed: f32,
) {
    let chassis = axles.chassis;
    let center = pose.position + pose.rotation * axles.center_of_mass;
    let arm = point - center;
    let up_dv = (0.12 * horiz_speed).clamp(0.25, 1.35);
    let impulse = Vec3::Y * (up_dv * chassis.mass_kg);
    car.velocity += chassis.inverse_mass(pose.rotation, impulse);
    car.angular_speed +=
        pose.rotation.conjugate() * chassis.inverse_inertia(pose.rotation, arm.cross(impulse));
    let bump_energy_j = (0.5 * chassis.mass_kg * up_dv * up_dv * 0.35).min(1_200.0);
    car.impacts.ground.record_with_energy(
        up_dv,
        bump_energy_j,
        (pose.rotation.conjugate() * arm).x,
        point,
        Vec3::Y,
    );
}

fn apply_passage_drag(car: &mut Car, pose: CarPose, axles: Axles, point: Vec3, vegetation: bool) {
    let (rate, limit) = if vegetation { (0.56, 5.2) } else { (0.48, 4.5) };
    let loss = (car.horizontal_speed() * rate).min(limit) * STEP;
    apply_drag_at(car, pose, axles, point, loss);
}

fn apply_drag_at(car: &mut Car, pose: CarPose, axles: Axles, point: Vec3, loss: f32) {
    let chassis = axles.chassis;
    let arm = point - (pose.position + pose.rotation * axles.center_of_mass);
    let spin = pose.rotation * car.angular_speed;
    let local_speed = car.horizontal_velocity() + spin.cross(arm).xz();
    let Some(direction) = local_speed.try_normalize() else {
        return;
    };
    let direction = vec3(direction.x, 0.0, direction.y);
    let impulse = loss * chassis.mass_kg;
    let stopping_impulse =
        local_speed.length() / chassis.inverse_mass_at(pose.rotation, arm, direction);
    let impulse = -direction * impulse.min(stopping_impulse * 0.35);
    let delta = chassis.inverse_mass(pose.rotation, impulse);
    car.velocity.x += delta.x;
    car.velocity.z += delta.z;
    car.angular_speed +=
        pose.rotation.conjugate() * chassis.inverse_inertia(pose.rotation, arm.cross(impulse));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_asphalt_terrain() -> Terrain {
        let vertices = vec![
            vec3(-50.0, 0.0, -50.0),
            vec3(50.0, 0.0, -50.0),
            vec3(50.0, 0.0, 50.0),
            vec3(-50.0, 0.0, 50.0),
        ];
        Terrain::from_geometry(
            vertices,
            vec![(crate::drive::terrain::ASPHALT, vec![[0, 1, 2], [0, 2, 3]])],
        )
    }

    fn plastic_bollard_prop(pos: Vec3) -> Prop {
        Prop::dynamic(DynamicPropSpec {
            origin: pos + Vec3::Y * 0.5,
            rotation: Quat::IDENTITY,
            shape: BodyShape::Box {
                half_extents: vec3(0.10, 0.50, 0.10),
            },
            mass_kg: 3.0,
            friction: 0.48,
            restitution: 0.25,
            aero_area_cd: 0.30,
            compliant: None,
            material: PropMaterial::Plastic,
            anchor: PropAnchorMode::Breakaway {
                break_impulse: 45.0,
                break_energy_j: 110.0,
                flex_max_rad: 0.22,
            },
            color_srgb: None,
        })
    }

    #[test]
    fn sign_and_chevron_car_energy_match_physical_bounds() {
        let car_mass = 1230.0;
        let post_36 = prop_car_energy_j(
            car_mass,
            10.0,
            FOLDING_SIGN_MASS_KG,
            FOLDING_SIGN_YIELD_J,
            FOLDING_SIGN_CAR_SHARE,
        );
        let post_110 = prop_car_energy_j(
            car_mass,
            110.0 / 3.6,
            FOLDING_SIGN_MASS_KG,
            FOLDING_SIGN_YIELD_J,
            FOLDING_SIGN_CAR_SHARE,
        );
        assert!((1_400.0..1_700.0).contains(&post_36), "post_36={post_36:.1}");
        assert!((3_200.0..3_900.0).contains(&post_110), "post_110={post_110:.1}");
    }

    #[test]
    fn plastic_bollard_snaps_ejects_stays_interactive_and_resets() {
        let terrain = flat_asphalt_terrain();
        let basis = BillboardBasis::new(Vec3::Z);
        let mut bollard = plastic_bollard_prop(Vec3::ZERO);
        let loss = bollard.strike(vec3(0.0, 0.5, 0.0), Vec3::Z, 15.0, basis, &terrain);
        assert!(loss > 0.0);
        for _ in 0..300 {
            bollard.step(&terrain);
        }
        let pose = bollard.transform(basis, 1.0).expect("bollard moved");
        assert!(pose.position.z > 1.0, "ejected bollard should travel forward, got {:?}", pose.position);
        bollard.reset();
        assert!(bollard.transform(basis, 1.0).is_none());
    }

    #[test]
    fn prop_strike_bends_folding_sign_and_launches_sign_board() {
        let terrain = flat_asphalt_terrain();
        let basis = BillboardBasis::new(Vec3::Z);

        let mut shrub = Prop::shrub(vec3(0.0, 0.0, 0.0), 1.2);
        let mut sign_post = Prop::folding_sign(vec3(0.0, 0.0, 0.0), 1.6);
        let shrub_loss = shrub.strike(vec3(0.0, 0.5, 0.0), Vec3::Z, 20.0, basis, &terrain);
        let post_loss = sign_post.strike(vec3(0.0, 0.5, 0.0), Vec3::Z, 20.0, basis, &terrain);
        assert!(post_loss > shrub_loss && shrub_loss > 0.0);

        for _ in 0..60 {
            sign_post.step(&terrain);
        }
        assert!(sign_post.transform(basis, 1.0).is_some());

        let board_tris = [
            [vec3(-0.3, 0.5, 0.0), vec3(0.3, 0.5, 0.0), vec3(0.3, 1.1, 0.0)],
            [vec3(-0.3, 0.5, 0.0), vec3(0.3, 1.1, 0.0), vec3(-0.3, 1.1, 0.0)],
        ];
        let mut board = Prop::sign(board_tris.into_iter());
        let board_loss = board.strike(vec3(0.0, 0.8, 0.0), Vec3::Z, 18.0, basis, &terrain);
        assert!(board_loss > 0.0);
        for _ in 0..600 {
            board.step(&terrain);
        }
        if let Shape::Dynamic(d) = &board.shape {
            assert!(d.body.sleeping, "sign board should eventually settle into sleep");
            assert!(!d.anchored);
        }
    }

    #[test]
    fn replay_props_reproduces_folding_sign_pole_and_dynamic_kick() {
        let terrain = flat_asphalt_terrain();
        let basis = BillboardBasis::new(Vec3::Z);
        let pole = Pole::new_with_profile(
            vec3(5.0, 0.0, 0.0),
            6.0,
            vec![vec3(0.0, 1.0, 0.0), vec3(0.0, 5.5, 0.0)],
            crate::drive::poles::PoleProfile::TIMBER,
        );
        let mut props = [
            Prop::folding_sign(vec3(0.0, 0.0, 0.0), 1.5),
            Prop::utility_pole(pole),
            plastic_bollard_prop(vec3(2.0, 0.0, 0.0)),
        ];
        let strikes = [
            PropStrike::FoldingOrFlying {
                id: 0,
                point: vec3(0.0, 0.6, 0.0),
                direction: Vec3::Z,
                speed: 15.0,
                billboard: basis,
            },
            PropStrike::Pole {
                id: 1,
                direction: Vec3::Z,
                impulse: 32_000.0,
            },
            PropStrike::DynamicKick {
                id: 2,
                point: vec3(2.0, 0.4, 0.0),
                linear_impulse: vec3(0.0, 6.0, 24.0),
                angular_impulse: vec3(2.0, 0.0, 0.0),
                break_anchor: true,
            },
        ];
        replay_props(&mut props, &strikes, &terrain);
        assert!(props[0].transform(basis, 1.0).is_some());
        assert!(props[1].transform(basis, 1.0).is_some());
        assert!(props[2].transform(basis, 1.0).is_some());
        if let Shape::UtilityPole(pole) = &props[1].shape {
            assert!(!pole.intact(), "pole should have fractured under 32 kN·s");
        }
        if let Shape::Dynamic(d) = &props[2].shape {
            assert!(!d.anchored && !d.body.sleeping);
        }
    }

    #[test]
    fn pole_resistance_profiles_differentiate_timber_metal_and_light_post() {
        use crate::drive::poles::PoleProfile;
        let terrain = flat_asphalt_terrain();
        let support = vec![vec3(0.0, 1.0, 0.0), vec3(0.0, 5.5, 0.0)];
        let mut timber = Pole::new_with_profile(Vec3::ZERO, 6.0, support.clone(), PoleProfile::TIMBER);
        let mut light = Pole::new_with_profile(Vec3::ZERO, 6.0, support, PoleProfile::LIGHT_POST);
        timber.strike(Vec3::Z, 16_000.0, &terrain);
        light.strike(Vec3::Z, 16_000.0, &terrain);
        assert!(timber.intact(), "timber pole should remain intact at 16 kN·s");
        assert!(!light.intact(), "light post should fracture at 16 kN·s");
    }

    #[test]
    fn fallen_pole_secondary_collision_bumps_crossing_car_without_launching_parked_car() {
        use crate::drive::{
            poles::PoleProfile,
            terrain::{ASPHALT, Ground},
        };
        let terrain = flat_asphalt_terrain();
        let support = vec![vec3(0.0, 1.0, 0.0), vec3(0.0, 5.5, 0.0)];
        let mut pole = Pole::new_with_profile(vec3(-2.0, 0.0, 0.0), 6.0, support, PoleProfile::TIMBER);
        pole.strike(Vec3::X, 35_000.0, &terrain);
        for _ in 0..600 {
            pole.step(&terrain);
        }
        assert!(pole.fallen_segment().is_some(), "pole should rest on the ground");

        let axles = Axles::new(
            [
                vec3(0.75, 0.31, 1.2),
                vec3(-0.75, 0.31, 1.2),
                vec3(0.75, 0.31, -1.2),
                vec3(-0.75, 0.31, -1.2),
            ],
            [0.31; 4],
        );
        let ground = Ground {
            height: 0.0,
            normal: Vec3::Y,
            surface: ASPHALT,
        };
        let obstacles = Obstacles::default();
        let collider = CarCollider::new([]);
        let basis = BillboardBasis::new(Vec3::Z);

        let mut moving = Car::at_start(vec3(0.5, 0.0, 0.0), 0.0, ground, axles);
        moving.velocity = vec3(0.0, 0.0, 15.0);
        let prev = moving;
        let mut props = [Prop::utility_pole(pole)];
        step_props(
            &mut props,
            &obstacles,
            &collider,
            &terrain,
            basis,
            prev.pose(),
            &mut moving,
            axles,
            None,
        );
        assert!(moving.velocity.y > 0.2, "crossing car should get upward bump (got {})", moving.velocity.y);
        assert!(moving.velocity.z < 15.0, "crossing car should experience drag");
        assert!(moving.impacts.ground.energy_j > 0.0, "crossing car should record ground impact");

        if let Shape::UtilityPole(p) = &mut props[0].shape {
            p.bump_cooldown = 0.0;
        }
        let mut parked = Car::at_start(vec3(0.5, 0.0, 0.0), 0.0, ground, axles);
        parked.velocity = Vec3::ZERO;
        let prev_parked = parked;
        step_props(
            &mut props,
            &obstacles,
            &collider,
            &terrain,
            basis,
            prev_parked.pose(),
            &mut parked,
            axles,
            None,
        );
        assert_eq!(parked.velocity.y, 0.0, "parked car must not be launched");
    }
}
