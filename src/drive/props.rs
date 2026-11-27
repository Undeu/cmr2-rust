use macroquad::prelude::*;

use super::{
    obstacles::{BillboardBasis, CarCollider, CarPose, Obstacles},
    physics::{Car, STEP},
    poles::Pole,
    suspension::{Axles, GRAVITY},
    terrain::Terrain,
};

pub(super) struct Prop {
    origin: Vec3,
    shape: Shape,
    motion: Option<Motion>,
}

enum Shape {
    Folding { height: f32, billboard: bool },
    Sign { support: Vec<Vec3> },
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

impl Prop {
    pub fn shrub(origin: Vec3, height: f32) -> Self {
        Self {
            origin,
            shape: Shape::Folding {
                height,
                billboard: true,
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
            shape: Shape::Sign { support },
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
                    (speed * 0.11).min(1.9)
                } else {
                    (speed * 0.25).min(4.4)
                }
            }
            Shape::Sign { .. } => {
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
                (speed * 0.027).min(0.8)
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
                Shape::Sign { support },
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
                } else if pose.position.y < -8.0 {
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
    previous: Car,
    car: &mut Car,
    axles: Axles,
) {
    let initial_travel = car.position - previous.position;
    if initial_travel != Vec3::ZERO || car.angular_speed != Vec3::ZERO {
        let pole_pose = |id: usize| match &props[id].shape {
            Shape::UtilityPole(pole) if pole.intact() => Some(pole.transform(1.0)),
            _ => None,
        };
        if let Some((id, impact)) = obstacles
            .hit_pole(collider, previous.pose(), initial_travel, pole_pose)
            .or_else(|| obstacles.hit_pole(collider, car.pose(), Vec3::ZERO, pole_pose))
            && let Shape::UtilityPole(pole) = &mut props[id].shape
        {
            pole.collide(car, axles, impact, initial_travel, terrain);
        }
    }
    let travel = car.position - previous.position;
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
            .hit_prop(collider, previous.pose(), travel, |id| {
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
            match prop.shape {
                Shape::Folding { billboard, .. } => {
                    apply_drag_at(car, pose, axles, point, loss);
                    if !billboard {
                        let local_x = (pose.rotation.conjugate() * (point - pose.position)).x;
                        car.impacts.sign.record(speed, local_x, point);
                    }
                }
                Shape::Sign { .. } if loss > 0.0 => {
                    let local_x = (pose.rotation.conjugate() * (point - pose.position)).x;
                    car.impacts.sign.record(speed, local_x, point);
                    flying_drag += loss;
                }
                Shape::Sign { .. } | Shape::UtilityPole(_) => {}
            }
        }
    }
    if travel != Vec3::ZERO
        && let Some(point) = obstacles.brush_contact(collider, previous.pose(), pose)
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
        }
        prop.step(terrain);
    }
    car.velocity -= car
        .velocity
        .clamp_length_max(flying_drag.min(car.velocity.length() * 0.4));
}

fn apply_passage_drag(car: &mut Car, pose: CarPose, axles: Axles, point: Vec3, vegetation: bool) {
    let (rate, limit) = if vegetation { (0.56, 5.2) } else { (0.48, 4.5) };
    let loss = (car.velocity.length() * rate).min(limit) * STEP;
    apply_drag_at(car, pose, axles, point, loss);
}

fn apply_drag_at(car: &mut Car, pose: CarPose, axles: Axles, point: Vec3, loss: f32) {
    let chassis = axles.chassis;
    let arm = point - (pose.position + pose.rotation * axles.center_of_mass);
    let spin = pose.rotation * car.angular_speed;
    let local_speed = car.velocity + spin.cross(arm).xz();
    let Some(direction) = local_speed.try_normalize() else {
        return;
    };
    let direction = vec3(direction.x, 0.0, direction.y);
    let impulse = loss * chassis.mass_kg;
    let stopping_impulse =
        local_speed.length() / chassis.inverse_mass_at(pose.rotation, arm, direction);
    let impulse = -direction * impulse.min(stopping_impulse * 0.35);
    car.velocity += (chassis.inverse_mass() * impulse).xz();
    car.angular_speed +=
        pose.rotation.conjugate() * chassis.inverse_inertia(pose.rotation, arm.cross(impulse));
}
