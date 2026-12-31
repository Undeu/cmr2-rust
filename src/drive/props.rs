use glam::*;

use super::{
    obstacles::{BillboardBasis, CarCollider, CarPose, Obstacles},
    physics::{Car, STEP},
    poles::Pole,
    suspension::{Axles, GRAVITY},
    terrain::Terrain,
};

// Lightweight ejectable rally/timing boards (`rsn_*`): thin plastic/Al plate on light stake.
const SIGN_BOARD_MASS_KG: f32 = 3.5;
const SIGN_BOARD_BREAKAWAY_J: f32 = 120.0;
const SIGN_BOARD_CAR_SHARE: f32 = 0.25;

// Roadside warning & chevron sign posts (`tsn_*`, `sgn_chv*`): EN 12767 Annex K
// galvanized steel tube (Ø60–76 mm S235JR, plastic hinge M_p * pi/2 ≈ 3.8 kJ) + plate.
const FOLDING_SIGN_MASS_KG: f32 = 14.0;
const FOLDING_SIGN_YIELD_J: f32 = 3_800.0;
const FOLDING_SIGN_CAR_SHARE: f32 = 0.35;

// Light plastic/wooden roadside delineator posts & bollards (`bol_bw1a`, `bol_bwa`, `bol_w1`, `pst_1a`, `con_rd1`).
const DELINEATOR_MASS_KG: f32 = 3.0;
const DELINEATOR_YIELD_J: f32 = 250.0;
const DELINEATOR_CAR_SHARE: f32 = 0.15;
const DELINEATOR_DRAG_SCALE: f32 = 0.30;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PropResistance {
    pub mass_kg: f32,
    pub yield_energy_j: f32,
    pub car_share: f32,
    pub drag_scale: f32,
}

impl PropResistance {
    pub const LIGHT_BOARD: Self = Self {
        mass_kg: SIGN_BOARD_MASS_KG,
        yield_energy_j: SIGN_BOARD_BREAKAWAY_J,
        car_share: SIGN_BOARD_CAR_SHARE,
        drag_scale: 1.0,
    };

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

    pub const DELINEATOR: Self = Self {
        mass_kg: DELINEATOR_MASS_KG,
        yield_energy_j: DELINEATOR_YIELD_J,
        car_share: DELINEATOR_CAR_SHARE,
        drag_scale: DELINEATOR_DRAG_SCALE,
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
    Sign {
        support: Vec<Vec3>,
        resistance: PropResistance,
    },
    UtilityPole(Pole),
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
    Flying {
        previous: SignPose,
        pose: SignPose,
        velocity: Vec3,
        spin: Vec3,
        resting: bool,
    },
}

#[derive(Clone, Copy)]
struct SignPose {
    position: Vec3,
    rotation: Quat,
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
}

pub(super) fn replay_props(props: &mut [Prop], strikes: &[PropStrike], terrain: &Terrain) {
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
        }
    }
    for prop in props {
        prop.step(terrain);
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

    pub fn folding_bollard(origin: Vec3, height: f32) -> Self {
        Self {
            origin,
            shape: Shape::Folding {
                height,
                billboard: false,
                resistance: PropResistance::DELINEATOR,
            },
            motion: None,
        }
    }

    pub fn sign(triangles: impl Iterator<Item = [Vec3; 3]>) -> Self {
        let mut support = Vec::new();
        for point in triangles.flatten() {
            if !support.contains(&point) {
                support.push(point);
            }
        }
        let (min, max) = support.iter().fold(
            (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
            |(min, max), &point| (min.min(point), max.max(point)),
        );
        let origin = (min + max) * 0.5;
        for point in &mut support {
            *point -= origin;
        }
        Self {
            origin,
            shape: Shape::Sign {
                support,
                resistance: PropResistance::LIGHT_BOARD,
            },
            motion: None,
        }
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

    pub fn reset(&mut self) {
        if let Shape::UtilityPole(pole) = &mut self.shape {
            pole.reset();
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
        match self.shape {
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
                let reach = height * 0.85;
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
                if is_shrub {
                    (speed * 0.11).min(1.9) * resistance.drag_scale
                } else {
                    (speed * 0.25).min(4.4) * resistance.drag_scale
                }
            }
            Shape::Sign { resistance, .. } => {
                let pose = SignPose {
                    position: self.origin,
                    rotation: Quat::IDENTITY,
                };
                let launch = direction * (speed * 0.74).clamp(0.65, 22.0);
                let velocity = launch + Vec3::Y * (0.85 + 0.14 * speed).min(4.8);
                let mut spin = (point - self.origin).cross(launch) * 3.6;
                spin += Vec3::Y.cross(direction) * (1.1 + speed * 0.07);
                self.motion = Some(Motion::Flying {
                    previous: pose,
                    pose,
                    velocity,
                    spin: spin.clamp_length_max(18.0),
                    resting: false,
                });
                (speed * 0.027).min(0.8) * resistance.drag_scale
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
            (
                Shape::Sign { support, .. },
                Some(Motion::Flying {
                    previous,
                    pose,
                    velocity,
                    spin,
                    resting,
                }),
            ) => {
                *previous = *pose;
                if *resting {
                    return;
                }
                velocity.y -= GRAVITY * STEP;
                pose.position += *velocity * STEP;
                pose.rotation = (Quat::from_scaled_axis(*spin * STEP) * pose.rotation).normalize();

                let contact = support
                    .iter()
                    .filter_map(|&local| {
                        let arm = pose.rotation * local;
                        let point = pose.position + arm;
                        let ground = terrain.ground(point.xz(), point.y)?;
                        let depth = ground.height + 0.015 - point.y;
                        (depth > 0.0).then_some((depth, arm, ground.normal))
                    })
                    .max_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((depth, arm, normal)) = contact {
                    pose.position.y += depth;
                    let speed = (*velocity + spin.cross(arm)).dot(normal);
                    let turn = arm.cross(normal);
                    let restitution = if speed < -1.0 { 0.2 } else { 0.0 };
                    let impulse = (-speed).max(0.0) * (1.0 + restitution)
                        / (1.0 + 3.6 * turn.length_squared());
                    *velocity += normal * impulse;
                    *spin += turn * (3.6 * impulse);
                    let tangent = *velocity - normal * velocity.dot(normal);
                    *velocity -= tangent.clamp_length_max(0.65 * impulse);
                    *spin *= 0.91;
                    *velocity *= 0.96;
                    // A brief low-speed contact on one corner is still a pivot.
                    // Let the board tip until its center is close to the support plane.
                    *resting = arm.dot(normal) > -0.45
                        && velocity.length_squared() < 0.05
                        && spin.length_squared() < 0.16;
                } else if pose.position.y < self.origin.y - 25.0 {
                    *resting = true;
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
            Shape::Sign { .. } => return None,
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
        if let Shape::UtilityPole(pole) = &self.shape {
            return pole.transform(fraction);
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
            Motion::Flying { previous, pose, .. } => (
                previous.position.lerp(pose.position, fraction),
                Mat3::from_quat(previous.rotation.slerp(pose.rotation, fraction)),
            ),
        };
        Some(PropTransform {
            origin: self.origin,
            position,
            axes,
            detached: false,
        })
    }
}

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
) {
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
    if travel != Vec3::ZERO || car.angular_speed != Vec3::ZERO {
        // Query the path the rigid scenery actually allowed the car to take.
        // Each prop gets one impact, and consumes only part of the car's speed.
        while let Some((id, point)) = obstacles
            .hit_prop(collider, previous_pose, travel, |id| {
                props[id].motion.is_none()
            })
            .or_else(|| {
                obstacles.hit_prop(collider, car.pose(), Vec3::ZERO, |id| {
                    props[id].motion.is_none()
                })
            })
        {
            let prop = &mut props[id];
            let loss = prop.strike(point, direction, speed, billboard, terrain);
            if let Some(strikes) = strikes.as_deref_mut() {
                strikes.push(PropStrike::FoldingOrFlying {
                    id,
                    point,
                    direction,
                    speed,
                    billboard,
                });
            }
            match prop.shape {
                Shape::Folding {
                    billboard,
                    resistance,
                    ..
                } => {
                    apply_drag_at(car, pose, axles, point, loss);
                    if !billboard {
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
                Shape::Sign { resistance, .. } if loss > 0.0 => {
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
                    flying_drag += loss;
                }
                Shape::Sign { .. } | Shape::UtilityPole(_) => {}
            }
        }
    }
    if travel != Vec3::ZERO
        && let Some(point) = obstacles.brush_contact(collider, previous_pose, pose)
    {
        apply_passage_drag(car, pose, axles, point, true);
    }
    for prop in props {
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

    #[test]
    fn sign_and_chevron_car_energy_match_physical_bounds() {
        let car_mass = 1230.0;
        // Timing board (rsn_*) stays below elastic bumper threshold even at 180 km/h.
        let board_110 = prop_car_energy_j(
            car_mass,
            110.0 / 3.6,
            SIGN_BOARD_MASS_KG,
            SIGN_BOARD_BREAKAWAY_J,
            SIGN_BOARD_CAR_SHARE,
        );
        let board_180 = prop_car_energy_j(
            car_mass,
            180.0 / 3.6,
            SIGN_BOARD_MASS_KG,
            SIGN_BOARD_BREAKAWAY_J,
            SIGN_BOARD_CAR_SHARE,
        );
        assert!((350.0..550.0).contains(&board_110), "board_110={board_110:.1}");
        assert!(board_180 < 1_200.0, "board_180={board_180:.1}");

        // Steel chevron / road sign post (EN 12767) spans ~1.5–5.7 kJ from 36 to 150 km/h.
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
        let post_150 = prop_car_energy_j(
            car_mass,
            150.0 / 3.6,
            FOLDING_SIGN_MASS_KG,
            FOLDING_SIGN_YIELD_J,
            FOLDING_SIGN_CAR_SHARE,
        );
        assert!((1_400.0..1_700.0).contains(&post_36), "post_36={post_36:.1}");
        assert!((3_200.0..3_900.0).contains(&post_110), "post_110={post_110:.1}");
        assert!((5_200.0..5_900.0).contains(&post_150), "post_150={post_150:.1}");

        // Very low speed is bounded by available car kinetic energy.
        let creep = prop_car_energy_j(
            car_mass,
            1.0,
            FOLDING_SIGN_MASS_KG,
            FOLDING_SIGN_YIELD_J,
            FOLDING_SIGN_CAR_SHARE,
        );
        assert!(creep <= 0.5 * car_mass * 1.0 * FOLDING_SIGN_CAR_SHARE + 1e-3);
    }

    #[test]
    fn delineator_car_energy_stays_below_spark_threshold_at_rally_speed() {
        let car_mass = 1230.0;
        let speed_110 = 110.0 / 3.6;
        let bollard_110 = prop_car_energy_j(
            car_mass,
            speed_110,
            DELINEATOR_MASS_KG,
            DELINEATOR_YIELD_J,
            DELINEATOR_CAR_SHARE,
        );
        let sign_110 = prop_car_energy_j(
            car_mass,
            speed_110,
            FOLDING_SIGN_MASS_KG,
            FOLDING_SIGN_YIELD_J,
            FOLDING_SIGN_CAR_SHARE,
        );
        assert!(
            bollard_110 < 260.0,
            "delineator energy at 110 km/h should stay below spark threshold, got {bollard_110:.1} J"
        );
        assert!(
            bollard_110 < sign_110 * 0.1,
            "delineator ({bollard_110:.1} J) should be much lighter than metal sign ({sign_110:.1} J)"
        );
        let eq_speed = (2.0 * bollard_110 / crate::drive::damage::REF_MASS_KG).sqrt();
        assert!(
            eq_speed < 0.65,
            "delineator equivalent speed should stay below 0.65 m/s, got {eq_speed:.3}"
        );
    }

    #[test]
    fn folding_bollard_folds_lightly_and_resets() {
        let terrain = flat_asphalt_terrain();
        let basis = BillboardBasis::new(Vec3::Z);
        let mut bollard = Prop::folding_bollard(Vec3::ZERO, 1.0);
        let mut sign_post = Prop::folding_sign(Vec3::ZERO, 1.6);
        let bollard_loss = bollard.strike(vec3(0.0, 0.5, 0.0), Vec3::Z, 15.0, basis, &terrain);
        let post_loss = sign_post.strike(vec3(0.0, 0.5, 0.0), Vec3::Z, 15.0, basis, &terrain);
        assert!(
            bollard_loss > 0.0 && bollard_loss < post_loss,
            "bollard_loss={bollard_loss}, post_loss={post_loss}"
        );
        for _ in 0..60 {
            bollard.step(&terrain);
        }
        let pose = bollard
            .transform(basis, 1.0)
            .expect("bollard should be folded after 60 steps");
        assert!(
            pose.axes.y_axis.y.abs() < 0.25,
            "expected bollard to lie flat, got y_axis={:?}",
            pose.axes.y_axis
        );
        bollard.reset();
        assert!(
            bollard.transform(basis, 1.0).is_none(),
            "bollard should return upright after reset"
        );
    }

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

    #[test]
    fn prop_car_energy_handles_edge_cases_and_scales_monotonically() {
        assert_eq!(prop_car_energy_j(1230.0, 0.0, 10.0, 1000.0, 0.3), 0.0);
        assert_eq!(prop_car_energy_j(1230.0, -5.0, 10.0, 1000.0, 0.3), 0.0);
        assert_eq!(prop_car_energy_j(0.0, 20.0, 10.0, 1000.0, 0.3), 0.0);

        let low = prop_car_energy_j(1230.0, 10.0, 14.0, 3_800.0, 0.35);
        let high = prop_car_energy_j(1230.0, 30.0, 14.0, 3_800.0, 0.35);
        assert!(high > low && low > 0.0);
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
        assert!(matches!(board.motion, Some(Motion::Flying { resting: true, .. })));
    }

    #[test]
    fn replay_props_reproduces_folding_sign_and_pole_strikes() {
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
        ];
        replay_props(&mut props, &strikes, &terrain);
        assert!(props[0].transform(basis, 1.0).is_some());
        assert!(props[1].transform(basis, 1.0).is_some());
        if let Shape::UtilityPole(pole) = &props[1].shape {
            assert!(!pole.intact(), "pole should have fractured under 32 kN·s");
        }
    }

    #[test]
    fn pole_resistance_profiles_differentiate_timber_metal_and_light_post() {
        use crate::drive::poles::PoleProfile;
        let terrain = flat_asphalt_terrain();
        let support = vec![vec3(0.0, 1.0, 0.0), vec3(0.0, 5.5, 0.0)];
        let mut timber = Pole::new_with_profile(Vec3::ZERO, 6.0, support.clone(), PoleProfile::TIMBER);
        let mut light = Pole::new_with_profile(Vec3::ZERO, 6.0, support, PoleProfile::LIGHT_POST);
        // 16 kN·s breaks a light post (14 kN·s) but only bends a timber pole (28 kN·s).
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

        // Moving car at 15 m/s crossing the fallen pole gets an upward bump + deceleration.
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

        // Parked car at 0 m/s does not get launched.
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

    #[test]
    fn ejected_panel_below_negative_eight_meters_keeps_falling() {
        use crate::drive::terrain::ASPHALT;
        let terrain = Terrain::new(crate::CollisionMesh {
            vertices: vec![
                [-50.0, -50.0, 50.0],
                [50.0, -50.0, 50.0],
                [-50.0, -50.0, -50.0],
                [50.0, -50.0, -50.0],
            ],
            surfaces: [(ASPHALT, vec![[0, 1, 2], [1, 3, 2]])].into(),
        });
        let mut prop = Prop {
            origin: vec3(0.0, -20.0, 0.0),
            shape: Shape::Sign {
                support: vec![vec3(0.0, 0.0, 0.0)],
                resistance: PropResistance::LIGHT_BOARD,
            },
            motion: Some(Motion::Flying {
                previous: SignPose {
                    position: vec3(0.0, -20.0, 0.0),
                    rotation: Quat::IDENTITY,
                },
                pose: SignPose {
                    position: vec3(0.0, -20.0, 0.0),
                    rotation: Quat::IDENTITY,
                },
                velocity: vec3(0.0, -2.0, 0.0),
                spin: Vec3::ZERO,
                resting: false,
            }),
        };
        prop.step(&terrain);
        let Some(Motion::Flying { pose, resting, .. }) = prop.motion else {
            panic!("sign should remain flying");
        };
        assert!(!resting, "panel at y = -20 should not freeze mid-air");
        assert!(pose.position.y < -20.0, "panel should continue falling under gravity");
    }
}
