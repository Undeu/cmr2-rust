use macroquad::prelude::*;

use super::{
    CarSetup, Tires,
    body_contact::{BodyContact, solve_body_contact},
    obstacles::{CarCollider, CarPose, NearbyObstacles},
    powertrain::Powertrain,
    suspension::{
        Alignment, Axles, ChassisSpec, GRAVITY, MASS, STEERING_LOCK, SuspensionForce, Wheel,
        WheelPose,
    },
    tarmac_hard,
    terrain::{Ground, Terrain},
    tire::{self, TireForces},
};

#[cfg(test)]
use super::suspension::SPRUNG_MASS;

pub(super) const STEP: f32 = 1.0 / 120.0;
pub(super) const CHASSIS_INERTIA: Vec3 = vec3(1450.0, MASS * 1.48, 530.0); // kg·m², estimated
const CONTACT_CLEARANCE: f32 = 0.0005;
const SCENERY_FRICTION: f32 = 0.20;
const POSE_SEARCH_ITERATIONS: usize = 8;
// Initial test setting: 400 N total at 150 km/h in level travel.
const DOWNFORCE_REFERENCE_SPEED: f32 = 150.0 / 3.6;
const STEERING_ASSIST_TRAVEL_SHARE: f32 = 0.25;
const STEERING_ASSIST_LIMIT: f32 = STEERING_ASSIST_TRAVEL_SHARE * STEERING_LOCK;
const STEERING_ASSIST_FULL_TORQUE_NM: f32 = 140.0;

#[derive(Clone, Copy, Default)]
pub(super) struct Controls {
    pub accelerate: f32,
    pub brake: f32,
    pub handbrake: bool,
    pub steer: f32,
    pub steering_assist: bool,
    // None selects automatic shifts; Some(0) holds a manually selected gear.
    pub shift: Option<i32>,
}

#[derive(Clone, Copy, Default)]
pub(super) struct TireContact {
    pub slip_speed: f32,
    pub rolling_speed: f32,
    pub surface: u16,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Impact {
    pub strength: f32,
    pub pan: f32,
    pub position: Vec3,
}

#[derive(Clone, Copy, Default)]
pub(super) struct Impacts {
    pub scenery: Impact,
    pub scrape: Impact,
    pub ground: Impact,
    pub sign: Impact,
}

impl Impact {
    pub fn record(&mut self, strength: f32, local_x: f32, position: Vec3) {
        if strength > self.strength {
            self.strength = strength;
            // In car coordinates positive X points left.
            self.pan = (-local_x / 0.85).clamp(-1.0, 1.0);
            self.position = position;
        }
    }
}

impl Impacts {
    pub fn accumulate(&mut self, next: Self) {
        for (loudest, hit) in [
            (&mut self.scenery, next.scenery),
            (&mut self.scrape, next.scrape),
            (&mut self.ground, next.ground),
            (&mut self.sign, next.sign),
        ] {
            if hit.strength > loudest.strength {
                *loudest = hit;
            }
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct SuspensionContact {
    pub ground: Option<Ground>,
    pub patch_position: Vec3,
    pub patch_velocity: Vec3,
    pub patch_forward: Vec3,
    pub tire_load: f32,
    pub tire_compression: f32,
    pub tire_normal_speed: f32,
    pub spring_force: f32,
    pub damper_force: f32,
    pub anti_roll_force: f32,
    pub anti_roll_link_force: f32,
    pub alignment: Alignment,
    pub damper_compression: f32,
    pub damper_speed: f32,
    pub damper_shaft_force: f32,
    pub bump_stop_force: f32,
    pub top_out_force: f32,
    pub hard_limit_force: f32,
    pub stop_force: f32,
    pub tire: TireForces,
}

struct WheelStep {
    suspension: SuspensionForce,
    ground: Option<Ground>,
    compression: f32,
    normal_speed: f32,
    hub_arm: Vec3,
    arm: Vec3,
    forward: Vec3,
    left: Vec3,
    patch: Option<tire::Patch>,
}

#[derive(Clone, Copy)]
pub(super) struct Car {
    pub position: Vec3,
    pub heading: f32,
    pub velocity: Vec2,
    pub vertical_speed: f32,
    pub pitch: f32,
    pub roll: f32,
    pub angular_speed: Vec3,
    pub steering: f32,
    pub steering_command: f32,
    pub wheels: [Wheel; 4],
    pub powertrain: Powertrain,
    pub(super) tires: Tires,
    steering_rate: f32,
    pub steering_bias: f32,
    pub steering_road_torque: f32,
    wheel_poses: [WheelPose; 4],
    pub suspension_contacts: [SuspensionContact; 4],
    pub aero_loads: [f32; 2],
    pub rack_mm: f32,
    pub roll_center_mm: [Option<f32>; 2],
    pub ackermann_percent: Option<f32>,
    pub bar_twist: [f32; 2],
    pub bar_torque: [f32; 2],
    pub underbody_loads: [f32; 3],
    pub body_contact: BodyContact,
    pub scenery_hits: u8,
    pub scenery_blocked_pose: bool,
    pub surface: u16,
    pub tire_contacts: [TireContact; 4],
    pub impacts: Impacts,
}

impl Car {
    pub fn at_start(position: Vec3, heading: f32, ground: Ground, axles: Axles) -> Self {
        let normal = Quat::from_rotation_y(-heading) * ground.normal;
        let mut car = Self {
            position: vec3(
                position.x,
                ground.height + axles.static_ride_height(),
                position.z,
            ),
            heading,
            velocity: Vec2::ZERO,
            vertical_speed: 0.0,
            pitch: normal.z.atan2(normal.y),
            roll: -normal.x.asin(),
            angular_speed: Vec3::ZERO,
            steering: 0.0,
            steering_command: 0.0,
            wheels: axles.wheels.map(|strut| Wheel {
                travel: strut.static_travel,
                ..Wheel::default()
            }),
            powertrain: Powertrain::default(),
            tires: Tires::default(),
            steering_rate: 1.0,
            steering_bias: 0.0,
            steering_road_torque: 0.0,
            wheel_poses: [WheelPose::default(); 4],
            suspension_contacts: [SuspensionContact::default(); 4],
            aero_loads: [0.0; 2],
            rack_mm: 0.0,
            roll_center_mm: [None; 2],
            ackermann_percent: None,
            bar_twist: [0.0; 2],
            bar_torque: [0.0; 2],
            underbody_loads: [0.0; 3],
            body_contact: BodyContact::default(),
            scenery_hits: 0,
            scenery_blocked_pose: false,
            surface: ground.surface,
            tire_contacts: [TireContact::default(); 4],
            impacts: Impacts::default(),
        };
        car.update_wheel_poses(axles);
        car
    }

    pub fn with_setup(mut self, setup: CarSetup) -> Self {
        self.powertrain = Powertrain::new(setup);
        self.tires = setup.tires;
        self.steering_rate = setup.steering_scale(false);
        self
    }

    pub fn with_sdk_setup(mut self, setup: CarSetup, powertrain: Powertrain) -> Self {
        self.powertrain = powertrain;
        self.tires = setup.tires;
        self.steering_rate = setup.steering_scale(true);
        self
    }

    pub fn update_spawn_suspension(&mut self, previous_axles: Axles, axles: Axles) {
        self.position.y += axles.static_ride_height() - previous_axles.static_ride_height();
        for (wheel, strut) in self.wheels.iter_mut().zip(axles.wheels) {
            wheel.travel = strut.static_travel;
        }
        self.update_wheel_poses(axles);
    }

    pub fn forward(&self) -> Vec2 {
        vec2(self.heading.sin(), self.heading.cos())
    }

    #[cfg(test)]
    pub(super) fn set_rolling_velocity(&mut self, velocity: Vec2, axles: Axles) {
        self.velocity = velocity;
        let rotation = self.rotation();
        for (wheel, strut) in self.wheels.iter_mut().zip(axles.wheels) {
            let forward = rotation * strut.pose(wheel.travel, self.steering).rotation * Vec3::Z;
            wheel.spin_rate = velocity.dot(forward.xz()) / strut.free_radius;
        }
        self.powertrain
            .set_rolling(self.wheels.map(|wheel| wheel.spin_rate));
    }

    fn rotation(&self) -> Quat {
        Quat::from_rotation_y(self.heading)
            * Quat::from_rotation_x(self.pitch)
            * Quat::from_rotation_z(self.roll)
    }

    fn set_rotation(&mut self, rotation: Quat) {
        let (heading, pitch, roll) = rotation.to_euler(EulerRot::YXZ);
        self.heading = heading.rem_euclid(std::f32::consts::TAU);
        self.pitch = pitch;
        self.roll = roll;
    }

    pub fn pose(&self) -> CarPose {
        CarPose {
            position: self.position,
            rotation: self.rotation(),
            wheels: self.wheel_poses,
        }
    }

    fn update_wheel_poses(&mut self, axles: Axles) {
        self.wheel_poses = std::array::from_fn(|i| {
            let wheel = self.wheels[i];
            let mut pose = axles.wheels[i].pose(wheel.travel, self.steering);
            pose.rotation *= Quat::from_rotation_x(wheel.spin);
            pose
        });
    }

    pub fn interpolate_for_render(self, next: Self, fraction: f32) -> Self {
        let pose = self.pose().interpolate(next.pose(), fraction);
        let mut interpolated = Self {
            position: pose.position,
            steering: self.steering.lerp(next.steering, fraction),
            steering_command: self.steering_command.lerp(next.steering_command, fraction),
            steering_bias: self.steering_bias.lerp(next.steering_bias, fraction),
            wheel_poses: pose.wheels,
            ..next
        };
        interpolated.set_rotation(pose.rotation);
        interpolated
    }

    pub fn step(
        &mut self,
        controls: Controls,
        terrain: &Terrain,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) -> bool {
        let previous = *self;
        self.impacts = Impacts::default();
        let body_rotation = self.rotation();
        let up = body_rotation * Vec3::Y;
        let ground_under_body = terrain.ground(
            self.position.xz(),
            self.position.y - axles.static_ride_height(),
        );
        let forward = self.forward();
        let speed = self.velocity.dot(forward);
        let ground_speed = self.velocity.length();
        let linear = axles.steering.linear_input_share;
        let response = axles.steering.response_per_s
            * self.steering_rate
            * steering_response_scale(ground_speed);
        self.steering_command = STEERING_LOCK * steering_input_curve(controls.steer, linear);
        self.steering_bias = if controls.steering_assist {
            steering_alignment_bias(
                self.steering_command,
                ground_speed,
                self.steering_road_torque,
            )
        } else {
            0.0
        };
        let target = self.steering_command + self.steering_bias;
        self.steering += (target - self.steering) * (response * STEP).min(1.0);
        self.steering_road_torque = 0.0;
        let velocity = vec3(self.velocity.x, self.vertical_speed, self.velocity.y);
        let omega = body_rotation * self.angular_speed;
        let center = self.position + body_rotation * axles.center_of_mass;
        self.rack_mm = axles.rack_displacement(self.steering) * 1000.0;
        let travel = self.wheels.map(|wheel| wheel.travel);
        let anti_roll = axles.anti_roll(travel);
        self.roll_center_mm = std::array::from_fn(|i| {
            axles
                .roll_center_height(i, travel)
                .map(|height| height * 1000.0)
        });
        self.bar_twist = std::array::from_fn(|i| anti_roll[i].twist);
        self.bar_torque = std::array::from_fn(|i| anti_roll[i].torque);

        let chassis = axles.chassis;
        let mut force = -Vec3::Y * chassis.sprung_mass() * GRAVITY;
        let mut torque = Vec3::ZERO;
        // Project the chassis down axis perpendicular to the airflow in still air.
        // Multiplying by speed squared here keeps the projection defined at rest.
        let downforce = (velocity * velocity.dot(up) - up * velocity.length_squared())
            / DOWNFORCE_REFERENCE_SPEED.powi(2);
        let aero_forces = chassis.aero_n_at_150_kmh.map(|load| downforce * load);
        self.aero_loads = aero_forces.map(Vec3::length);
        for (z, aero_force) in axles.axle_z.into_iter().zip(aero_forces) {
            let arm = body_rotation * Vec3::Z * (z - axles.center_of_mass.z);
            force += aero_force;
            torque += arm.cross(aero_force);
        }

        let wheel_steps: [WheelStep; 4] = std::array::from_fn(|i| {
            let strut = axles.wheels[i];
            let wheel = self.wheels[i];
            let suspension = strut.suspension_force(wheel, anti_roll[i / 2].wheel_force[i % 2]);
            let radius = strut.free_radius + tarmac_hard::RADIUS_GROWTH * wheel.spin_rate.abs();
            let pose = strut.pose(wheel.travel, self.steering);
            let hub = self.position + body_rotation * (strut.hub + pose.offset);
            let rotation = body_rotation * pose.rotation;
            let axle = rotation * Vec3::X;
            let hub_speed = velocity + omega.cross(hub - center) + up * wheel.speed;
            let ground = terrain.ground(hub.xz(), hub.y - radius);
            let mut step = WheelStep {
                suspension,
                ground,
                compression: 0.0,
                normal_speed: 0.0,
                hub_arm: hub - center,
                arm: hub - center,
                forward: Vec3::ZERO,
                left: Vec3::ZERO,
                patch: None,
            };
            if let Some(ground) = ground {
                let normal = ground.normal;
                let axial = normal.dot(axle).clamp(-1.0, 1.0);
                let radial = (normal - axle * axial).normalize_or_zero();
                let radial_alignment = radial.dot(normal);
                let distance = (hub.y - ground.height) * normal.y;
                step.normal_speed = hub_speed.dot(normal);
                let mut load = 0.0;
                if distance > 0.0 && radial_alignment > f32::EPSILON {
                    step.compression = radius - distance / radial_alignment;
                    if step.compression > 0.0 {
                        let rate = tarmac_hard::vertical_rate(tarmac_hard::IDEAL_PRESSURE);
                        // Implicit midpoint normal reaction for the unsprung mass.
                        // Compression changes with the hub's travel along the road normal.
                        let suspension_alignment = up.dot(normal);
                        let wheel_mass = strut.setup.unsprung_mass;
                        let normal_acceleration = (-GRAVITY * up.y
                            - step.suspension.total / wheel_mass)
                            * suspension_alignment;
                        let inverse_normal_mass = suspension_alignment.powi(2) / wheel_mass;
                        let half_step = 0.5 * STEP;
                        let compression_at_midstep = step.compression
                            - (step.normal_speed + 0.5 * normal_acceleration * half_step)
                                * half_step
                                / radial_alignment;
                        let speed_at_midstep = step.normal_speed + normal_acceleration * half_step;
                        let feedback = half_step
                            * inverse_normal_mass
                            * (tarmac_hard::DAMPING + 0.5 * rate * half_step / radial_alignment);
                        load = ((rate * compression_at_midstep
                            - tarmac_hard::DAMPING * speed_at_midstep)
                            / (1.0 + feedback))
                            .max(0.0);
                    }
                }
                if load > 0.0 {
                    let loaded_radius = radius - step.compression;
                    step.arm -= radial * loaded_radius;
                    step.left = (axle - normal * axial).normalize_or_zero();
                    step.forward = step.left.cross(normal);
                    let patch_velocity = velocity + omega.cross(step.arm) + up * wheel.speed;
                    step.patch = Some(tire::Patch {
                        surface: tire::Surface::from_id(ground.surface, self.tires),
                        grip_scale: chassis.tire_grip_scale[i / 2],
                        speed: vec2(
                            patch_velocity.dot(step.forward),
                            patch_velocity.dot(step.left),
                        ),
                        lateral_response: 0.0,
                        load,
                        free_radius: radius,
                        loaded_radius,
                        camber: -axial.asin(),
                    });
                }
            }
            step
        });
        let wheels = self.wheels;
        let rotation_steps = self.powertrain.step(
            controls,
            speed,
            ground_speed,
            wheels.map(|wheel| wheel.spin_rate),
            |i, rotation| {
                if let Some(patch) = wheel_steps[i].patch {
                    let mut wheel = wheels[i];
                    patch.solve(&mut wheel, rotation);
                    wheel.spin_rate
                } else {
                    rotation.spin_rate(0.0, 0.0)
                }
            },
        );

        let mut over_terrain = ground_under_body.is_some();
        let mut strongest_load = 0.0;
        for (i, (step, rotation_step)) in wheel_steps.into_iter().zip(rotation_steps).enumerate() {
            let strut = axles.wheels[i];
            let wheel = &mut self.wheels[i];
            let WheelStep {
                suspension,
                ground,
                compression,
                normal_speed,
                hub_arm,
                arm,
                forward,
                left,
                patch,
            } = step;
            over_terrain |= ground.is_some();
            let mut tire_force = Vec3::ZERO;
            let mut audio = TireContact::default();
            let mut tire = TireForces::default();
            let mut load = 0.0;
            if let (Some(mut patch), Some(ground)) = (patch, ground) {
                load = patch.load;
                if load > strongest_load {
                    strongest_load = load;
                    self.surface = ground.surface;
                }
                if patch.speed.length() < 1.0 {
                    // Include the preceding contacts for the final lateral solve near standstill.
                    let acceleration = force * chassis.inverse_mass()
                        + chassis.inverse_inertia(body_rotation, torque).cross(arm);
                    patch.speed.y += acceleration.dot(left) * STEP;
                    patch.lateral_response =
                        chassis.inverse_mass_at(body_rotation, arm, left) * STEP;
                }
                tire = patch.solve(wheel, &rotation_step);
                tire_force = ground.normal * load + forward * tire.force.x + left * tire.force.y;
                torque += ground.normal * tire.aligning_moment;
                if controls.steering_assist && i < 2 {
                    let (pivot, axis) = strut.steering_axis(wheel.travel, self.steering);
                    let lever = arm - body_rotation * (pivot - axles.center_of_mass);
                    self.steering_road_torque += (body_rotation * axis)
                        .dot(lever.cross(tire_force) + ground.normal * tire.aligning_moment);
                }
                audio = TireContact {
                    slip_speed: tire.slip_speed,
                    rolling_speed: patch.speed.x.abs() * (load / 1_800.0).min(1.0),
                    surface: ground.surface,
                };
            } else {
                wheel.spin_rate = rotation_step.spin_rate(0.0, 0.0);
                wheel.relaxed_slip = Vec2::ZERO;
                wheel.normalized_slip = 0.0;
            }
            self.tire_contacts[i] = audio;

            let wheel_weight = -Vec3::Y * (strut.setup.unsprung_mass * GRAVITY);
            let unsprung_force = tire_force + wheel_weight;
            let wheel_before = *wheel;
            let free_speed = wheel.speed
                + (unsprung_force.dot(up) - suspension.total) / strut.setup.unsprung_mass * STEP;
            let damped_speed = strut.hydraulic_stop_speed(wheel.travel, free_speed, STEP);
            let hydraulic_force = strut.setup.unsprung_mass * (free_speed - damped_speed) / STEP;
            let next_travel =
                (wheel.travel + damped_speed * STEP).clamp(-strut.setup.droop, strut.setup.bump);
            wheel.speed = (next_travel - wheel.travel) / STEP;
            wheel.travel = next_travel;
            let stop_force = strut.setup.unsprung_mass * (damped_speed - wheel.speed) / STEP;
            let bump_stop_force = suspension.bump_stop + hydraulic_force;
            self.suspension_contacts[i] = SuspensionContact {
                ground,
                patch_position: center + arm,
                patch_velocity: velocity + omega.cross(arm) + up * wheel_before.speed,
                patch_forward: forward,
                tire_load: load,
                tire_compression: compression,
                tire_normal_speed: normal_speed,
                spring_force: suspension.spring,
                damper_force: suspension.damper,
                anti_roll_force: suspension.anti_roll,
                anti_roll_link_force: anti_roll[i / 2].link_force[i % 2],
                alignment: strut.alignment(wheel_before, self.steering),
                damper_compression: suspension.compression,
                damper_speed: suspension.speed,
                damper_shaft_force: suspension.damper_shaft_force,
                bump_stop_force,
                top_out_force: -suspension.top_out,
                hard_limit_force: stop_force,
                stop_force: bump_stop_force - suspension.top_out + stop_force,
                tire,
            };
            let suspension_reaction =
                up * (suspension.total + hydraulic_force + stop_force - unsprung_force.dot(up));
            let hub_force = wheel_weight + suspension_reaction;
            force += tire_force + hub_force;
            // Only the road force acts at the contact patch. Wheel weight
            // and the reaction to relative wheel acceleration act at the hub.
            torque += arm.cross(tire_force) + hub_arm.cross(hub_force);

            wheel.spin = (wheel.spin + wheel.spin_rate * STEP).rem_euclid(std::f32::consts::TAU);
        }
        self.ackermann_percent = axles.ackermann_percent([
            self.suspension_contacts[0].alignment.steer_deg,
            self.suspension_contacts[1].alignment.steer_deg,
        ]);
        self.powertrain
            .finish(self.wheels.map(|wheel| wheel.spin_rate));

        // Skid plate and underbody support when the car runs out of wheel travel.
        self.underbody_loads = [0.0; 3];
        for (index, local) in axles.underbody.into_iter().enumerate() {
            let point = self.position + body_rotation * local;
            if let Some(ground) = terrain.ground(point.xz(), point.y) {
                over_terrain = true;
                let depth = (ground.height - point.y) * ground.normal.y;
                if depth > 0.0 {
                    let arm = point - center;
                    let normal_speed = (velocity + omega.cross(arm)).dot(ground.normal);
                    let load = (130_000.0 * depth - 5500.0 * normal_speed).max(0.0);
                    self.underbody_loads[index] = load;
                    if previous.underbody_loads[index] == 0.0 && normal_speed < -1.6 {
                        let shock = load * STEP * (chassis.inverse_mass() * ground.normal).length();
                        self.impacts
                            .ground
                            .record(shock, local.x, point.with_y(ground.height));
                    }
                    let reaction = ground.normal * load;
                    force += reaction;
                    torque += arm.cross(reaction);
                }
            }
        }
        // The chassis carries the wheel masses in the horizontal plane.
        let horizontal_acceleration = force.xz() / chassis.mass_kg;
        self.velocity += horizontal_acceleration * STEP;
        self.vertical_speed += force.y / chassis.sprung_mass() * STEP;
        let inertia = Vec3::from_array(chassis.inertia_kg_m2);
        let body_torque = body_rotation.conjugate() * torque;
        let angular_acceleration =
            |spin: Vec3| (body_torque - spin.cross(inertia * spin)) / inertia;
        let mid_spin = self.angular_speed + angular_acceleration(self.angular_speed) * (0.5 * STEP);
        self.angular_speed += angular_acceleration(mid_spin) * STEP;
        // Angular speed is expressed in the body frame. Compose the rotation
        // there so a contact torque still acts in the right direction upside down.
        let new_rotation = body_rotation * Quat::from_scaled_axis(mid_spin * STEP);
        self.set_rotation(new_rotation);

        self.update_wheel_poses(axles);
        let shift = body_rotation * axles.center_of_mass - new_rotation * axles.center_of_mass;
        self.scenery_hits = 0;
        self.move_against_obstacles(
            obstacles,
            collider,
            previous.pose(),
            vec3(
                self.velocity.x * STEP + shift.x,
                self.vertical_speed * STEP + shift.y,
                self.velocity.y * STEP + shift.z,
            ),
            axles,
        );

        self.scenery_blocked_pose = obstacles.overlaps(collider, self.pose());
        if self.scenery_blocked_pose {
            // Advance as far as the obstacle allows. The collision impulse and
            // spring velocities remain available on the next physics tick.
            self.limit_pose_against_obstacles(previous, obstacles, collider, axles);
        }

        let (contact, lift) = solve_body_contact(self, terrain, collider, axles, previous.pose());
        self.body_contact = contact;
        if lift > 0.0 {
            let pose = self.pose();
            let travel = Vec3::Y * lift;
            let allowed = obstacles.cast(collider, pose, travel).map_or(1.0, |hit| {
                self.scenery_hits += 1;
                (hit.time - CONTACT_CLEARANCE / lift).max(0.0)
            });
            self.position += travel * allowed;
        }
        over_terrain || self.body_contact.penetration > 0.0
    }

    fn move_against_obstacles(
        &mut self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        old_pose: CarPose,
        mut travel: Vec3,
        axles: Axles,
    ) {
        // Spend the rest of the step sliding along the plane of contact.
        let mut remaining = STEP;
        for _ in 0..4 {
            let pose = CarPose {
                position: self.position,
                ..old_pose
            };
            let Some(impact) = obstacles.cast(collider, pose, travel) else {
                self.position += travel;
                break;
            };
            self.scenery_hits += 1;
            let approach = -travel.dot(impact.normal);
            let fraction = (impact.time - CONTACT_CLEARANCE / approach.max(1e-7)).max(0.0);
            let center_at_impact = pose.position + travel * impact.time;
            self.position += travel * fraction;
            remaining *= 1.0 - impact.time;
            travel *= 1.0 - fraction;
            let center = center_at_impact + pose.rotation * axles.center_of_mass;
            let change = self.apply_scenery_impulse(
                impact.point,
                center,
                impact.response_normal,
                axles.chassis,
            );
            travel += change * remaining;
            travel -= impact.normal * travel.dot(impact.normal).min(0.0);
        }
    }

    fn apply_scenery_impulse(
        &mut self,
        point: Vec3,
        center: Vec3,
        normal: Vec3,
        chassis: ChassisSpec,
    ) -> Vec3 {
        let arm = point - center;
        let rotation = self.rotation();
        let velocity = vec3(self.velocity.x, self.vertical_speed, self.velocity.y);
        let omega = rotation * self.angular_speed;
        let speed = velocity + omega.cross(arm);
        let approach = speed.dot(normal);
        if approach >= 0.0 {
            return Vec3::ZERO;
        }
        // An inelastic normal impulse transfers translation to rotation at the
        // actual contact, with Coulomb friction retaining glancing motion.
        let magnitude = -approach / chassis.inverse_mass_at(rotation, arm, normal);
        let normal_impulse = normal * magnitude;
        let speed = speed
            + chassis.inverse_mass() * normal_impulse
            + chassis
                .inverse_inertia(rotation, arm.cross(normal_impulse))
                .cross(arm);
        let tangent = speed - normal * speed.dot(normal);
        let direction = tangent.normalize_or_zero();
        let friction = if direction == Vec3::ZERO {
            Vec3::ZERO
        } else {
            -direction
                * (tangent.length() / chassis.inverse_mass_at(rotation, arm, direction))
                    .min(SCENERY_FRICTION * magnitude)
        };
        let impulse = normal_impulse + friction;
        let local_x = (rotation.conjugate() * arm).x;
        let shock = (normal_impulse * chassis.inverse_mass()).length();
        if tangent.length() > -approach * 2.5 && shock < 2.7 {
            self.impacts.scrape.record(shock, local_x, point);
        } else {
            self.impacts.scenery.record(shock, local_x, point);
        }
        let change = chassis.inverse_mass() * impulse;
        self.velocity += change.xz();
        self.vertical_speed += change.y;
        self.angular_speed +=
            (rotation.conjugate() * arm.cross(impulse)) / Vec3::from_array(chassis.inertia_kg_m2);
        change
    }

    fn limit_pose_against_obstacles(
        &mut self,
        previous: Self,
        obstacles: NearbyObstacles<'_>,
        collider: &CarCollider,
        axles: Axles,
    ) {
        let end = self.position;
        let start = CarPose {
            position: self.position,
            ..previous.pose()
        };
        // A grazing translation can end up inside a triangle at float precision.
        // Find a clear origin with the original shape before advancing its pose.
        if obstacles.overlaps(collider, start) {
            let original = previous.pose();
            let fraction = clear_fraction(|fraction| {
                let pose = CarPose {
                    position: original.position.lerp(end, fraction),
                    ..original
                };
                obstacles.overlaps(collider, pose)
            });
            self.position = original.position.lerp(end, fraction);
        }
        let fraction = clear_fraction(|fraction| {
            let pose = self.pose_at_fraction(previous, fraction, axles);
            obstacles.overlaps(collider, pose.pose())
        });
        *self = self.pose_at_fraction(previous, fraction, axles);
    }

    fn pose_at_fraction(self, previous: Self, fraction: f32, axles: Axles) -> Self {
        let mut pose = self;
        pose.set_rotation(previous.rotation().slerp(self.rotation(), fraction));
        pose.steering = previous.steering + fraction * (self.steering - previous.steering);
        for (wheel, old) in pose.wheels.iter_mut().zip(previous.wheels) {
            wheel.travel = old.travel + fraction * (wheel.travel - old.travel);
            wheel.spin =
                (old.spin + fraction * wheel.spin_rate * STEP).rem_euclid(std::f32::consts::TAU);
        }
        pose.update_wheel_poses(axles);
        pose
    }
}

fn steering_input_curve(input: f32, linear: f32) -> f32 {
    let input = input.clamp(-1.0, 1.0);
    input * (linear + (1.0 - linear) * input.abs())
}

fn steering_alignment_bias(driver_target: f32, speed_mps: f32, road_torque: f32) -> f32 {
    let rolling = ((speed_mps * 3.6 - 4.0) / 11.0).clamp(0.0, 1.0);
    // Reserve the last few degrees of travel so full stick always reaches the stop.
    let limit = STEERING_ASSIST_LIMIT.min(STEERING_LOCK - driver_target.abs());
    let bias = STEERING_ASSIST_LIMIT * (road_torque / STEERING_ASSIST_FULL_TORQUE_NM);
    bias.clamp(-limit, limit) * rolling
}

fn steering_response_scale(speed_mps: f32) -> f32 {
    const START_KMH: f32 = 30.0;
    const END_KMH: f32 = 160.0;
    const LOW_SPEED_SCALE: f32 = 0.78;
    const HIGH_SPEED_SCALE: f32 = 0.37;
    let t = ((speed_mps * 3.6 - START_KMH) / (END_KMH - START_KMH)).clamp(0.0, 1.0);
    let blend = t * t * (3.0 - 2.0 * t);
    LOW_SPEED_SCALE - (LOW_SPEED_SCALE - HIGH_SPEED_SCALE) * blend
}

fn clear_fraction(mut overlaps: impl FnMut(f32) -> bool) -> f32 {
    let mut safe = 0.0;
    let mut blocked = 1.0;
    for _ in 0..POSE_SEARCH_ITERATIONS {
        let fraction = (safe + blocked) * 0.5;
        if overlaps(fraction) {
            blocked = fraction;
        } else {
            safe = fraction;
        }
    }
    safe
}

#[cfg(test)]
mod tests {
    use super::super::Adjustment;
    use super::super::obstacles::{BillboardBasis, Obstacles};
    use super::*;
    use crate::CollisionMesh;

    fn setup(slope: f64) -> (Terrain, Car, Axles) {
        setup_on_surface(slope, 13)
    }

    fn setup_on_surface(slope: f64, surface: u16) -> (Terrain, Car, Axles) {
        let terrain = Terrain::new(CollisionMesh {
            vertices: vec![
                [-2000.0, 2000.0, slope],
                [2000.0, 2000.0, slope],
                [-2000.0, -2000.0, -slope],
                [2000.0, -2000.0, -slope],
            ],
            surfaces: [(surface, vec![[0, 1, 2], [1, 3, 2]])].into(),
        });
        let axles = Axles::new(
            [
                vec3(0.76, -0.323, 1.16),
                vec3(-0.76, -0.323, 1.16),
                vec3(0.76, -0.323, -1.29),
                vec3(-0.76, -0.323, -1.29),
            ],
            [0.327; 4],
        );
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        (
            terrain,
            Car::at_start(Vec3::ZERO, 0.0, ground, axles),
            axles,
        )
    }

    fn suspension_test_spawn(
        terrain: &Terrain,
        mut axles: Axles,
        detent: Option<i32>,
    ) -> (Car, Axles) {
        if let Some(detent) = detent {
            let mut settings = CarSetup::default();
            settings.set_position(Adjustment::Suspension, detent);
            axles.tune_suspension(settings);
        }
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        (Car::at_start(Vec3::ZERO, 0.0, ground, axles), axles)
    }

    fn run(car: &mut Car, controls: Controls, terrain: &Terrain, axles: Axles, steps: usize) {
        let obstacles = Obstacles::default();
        let nearby = obstacles.at(BillboardBasis::new(Vec3::Z));
        let collider = CarCollider::single(Vec::new());
        for _ in 0..steps {
            assert!(car.step(controls, terrain, nearby, &collider, axles));
        }
    }

    fn with_original_gearing(car: Car) -> Car {
        // Keep the suspension and wall tests at their original 100% final drive.
        car.with_setup(CarSetup::PHYSICS_REFERENCE)
    }

    fn slip_angle(car: &Car) -> f32 {
        let forward = car.forward();
        forward
            .perp_dot(car.velocity)
            .atan2(forward.dot(car.velocity))
            .abs()
    }

    #[test]
    fn suspension_detents_settle_at_the_requested_ride_height() {
        let (terrain, _, base_axles) = setup(0.0);
        let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
        for (stock, height_step) in [(CarSetup::default(), 5), (CarSetup::france(), 4)] {
            let mut settings = stock;
            let mut center_axles = base_axles;
            center_axles.tune_suspension(settings);
            let center_bars = center_axles.anti_roll([0.0; 4]);
            let mut previous_wheel_rates = [0.0; 4];
            for detent in 0..=Adjustment::Suspension.last_position() {
                settings.set_position_from(Adjustment::Suspension, detent, stock);
                let mut axles = base_axles;
                axles.tune_suspension(settings);
                let mut car = Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_setup(settings);
                let target = base_axles.ride_height
                    + (stock.ride_height_mm() + (5 - detent) * height_step) as f32 * 0.001;
                assert!((car.position.y - target).abs() < 1e-6);
                for (i, (wheel, strut)) in car.wheels.into_iter().zip(axles.wheels).enumerate() {
                    let hub_offset = strut.pose(wheel.travel, 0.0).offset.y;
                    assert!((car.position.y + hub_offset - base_axles.ride_height).abs() < 1e-6);
                    let force = strut.suspension_force(wheel, 0.0);
                    let sprung_load = strut.static_load - strut.setup.unsprung_mass * GRAVITY;
                    assert!((force.total - sprung_load).abs() < 0.01);
                    assert_eq!(force.bump_stop, 0.0);
                    assert_eq!(force.top_out, 0.0);
                    let compressed = Wheel {
                        travel: wheel.travel + 0.005,
                        ..wheel
                    };
                    let wheel_rate =
                        (strut.suspension_force(compressed, 0.0).spring - force.spring) / 0.005;
                    assert!(wheel_rate > previous_wheel_rates[i]);
                    previous_wheel_rates[i] = wheel_rate;
                }
                for (bar, center) in axles
                    .anti_roll(car.wheels.map(|wheel| wheel.travel))
                    .into_iter()
                    .zip(&center_bars)
                {
                    assert_eq!(bar.stiffness, center.stiffness);
                    assert!(bar.twist.abs() < 1e-5);
                }
                run(
                    &mut car,
                    Controls {
                        handbrake: true,
                        ..Controls::default()
                    },
                    &terrain,
                    axles,
                    360,
                );
                assert!(
                    (car.position.y - target).abs() < 0.002,
                    "detent {detent}: {}",
                    car.position.y - target
                );
            }
        }
    }

    #[test]
    fn tarmac_206_controls_roll_pitch_and_repeated_bumps() {
        use super::super::terrain::ASPHALT;

        let (flat, _, base_axles) = setup_on_surface(0.0, ASPHALT);
        let road = CarSetup::france();
        let previous: CarSetup =
            serde_json::from_str(r#"{"tires":"dry_tarmac","gearing":-12.5,"suspension":10}"#)
                .unwrap();
        let braking = Controls {
            brake: 0.65,
            ..Controls::default()
        };
        let steering = Controls {
            steer: 0.22,
            ..Controls::default()
        };
        let rows = [
            (-10.0, 0.0),
            (4.0, 0.0),
            (4.65, 0.035),
            (5.3, 0.0),
            (6.1, 0.0),
            (6.75, 0.035),
            (7.4, 0.0),
            (60.0, 0.0),
        ];
        let bumps = Terrain::new(CollisionMesh {
            vertices: rows
                .into_iter()
                .flat_map(|(z, height)| [[-5.0, -z, height], [5.0, -z, height]])
                .collect(),
            surfaces: [(
                ASPHALT,
                (0..rows.len() - 1)
                    .flat_map(|row| {
                        let a = row * 2;
                        [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
                    })
                    .collect(),
            )]
            .into(),
        });
        let prepare = |settings, terrain: &Terrain| {
            let mut axles = base_axles;
            axles.tune_suspension(settings);
            let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
            let mut car = Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_setup(settings);
            car.set_rolling_velocity(Vec2::Y * 20.0, axles);
            (car, axles)
        };
        let maneuver = |settings, input| {
            let (mut car, axles) = prepare(settings, &flat);
            let mut pitch_peak = 0.0_f32;
            let mut roll_peak = 0.0_f32;
            for _ in 0..60 {
                run(&mut car, input, &flat, axles, 1);
                pitch_peak = pitch_peak.max(car.pitch.abs());
                roll_peak = roll_peak.max(car.roll.abs());
            }
            (car, pitch_peak, roll_peak)
        };
        let (_, old_pitch, _) = maneuver(previous, braking);
        let (braked, pitch, _) = maneuver(road, braking);
        let (_, _, old_roll) = maneuver(previous, steering);
        let (cornered, _, roll) = maneuver(road, steering);
        println!(
            "Peak braking pitch {:.2}° → {:.2}°, peak cornering roll {:.2}° → {:.2}°",
            old_pitch.to_degrees(),
            pitch.to_degrees(),
            old_roll.to_degrees(),
            roll.to_degrees(),
        );
        assert!(braked.velocity.length() < 17.5 && pitch < old_pitch * 0.85);
        assert!(cornered.velocity.x > 0.5 && roll < old_roll * 0.85);

        for detent in [0, 5, 10] {
            let mut settings = road;
            settings.set_position_from(Adjustment::Suspension, detent, road);
            let (mut car, axles) = prepare(settings, &bumps);
            for strut in axles.wheels {
                let wheel = |travel| strut.pose(travel, 0.0).offset.y;
                let range = wheel(strut.setup.bump) - wheel(-strut.setup.droop);
                let available_bump = wheel(strut.setup.bump) - wheel(strut.static_travel);
                let available_droop = wheel(strut.static_travel) - wheel(-strut.setup.droop);
                assert!((0.14..0.18).contains(&range));
                assert!(available_bump > 0.05 && available_droop > 0.05);
            }
            let mut unloaded = [0; 4];
            for _ in 0..120 {
                run(&mut car, Controls::default(), &bumps, axles, 1);
                assert_eq!(car.underbody_loads, [0.0; 3], "detent {detent}");
                for (lost, contact) in unloaded.iter_mut().zip(car.suspension_contacts) {
                    *lost += usize::from(contact.tire_load < 50.0);
                    assert!(contact.hard_limit_force.abs() < 1.0, "detent {detent}");
                }
            }
            println!("Detent {detent}: unloaded ticks {unloaded:?}");
            assert!(unloaded.into_iter().all(|ticks| ticks < 15));
            assert!(car.vertical_speed.abs() < 0.1 && car.position.z > 17.0);
        }

        let (mut landing, axles) = prepare(road, &flat);
        landing.position.y += 0.08;
        let mut peak_hydraulic_force = 0.0_f32;
        for _ in 0..180 {
            run(&mut landing, Controls::default(), &flat, axles, 1);
            assert_eq!(landing.underbody_loads, [0.0; 3]);
            for contact in landing.suspension_contacts {
                peak_hydraulic_force = peak_hydraulic_force.max(contact.bump_stop_force);
                assert!(contact.hard_limit_force.abs() < 1.0);
            }
        }
        assert!(peak_hydraulic_force > 100.0);
        assert!(landing.vertical_speed.abs() < 0.02);
    }

    #[test]
    fn setup_changes_rack_speed_and_gravel_braking_grip() {
        let (terrain, baseline, axles) = setup(0.0);
        let mut baseline = baseline.with_setup(CarSetup::default());
        let mut settings = CarSetup::default();
        settings.adjust(Adjustment::Steering, 5);
        let mut tuned = baseline.with_setup(settings);
        let steer = Controls {
            steer: 0.5,
            ..Controls::default()
        };
        run(&mut baseline, steer, &terrain, axles, 1);
        run(&mut tuned, steer, &terrain, axles, 1);
        let expected = settings.steering_rate_percent() as f32
            / CarSetup::default().steering_rate_percent() as f32;
        assert!(tuned.rack_mm.abs() > baseline.rack_mm.abs());
        assert!((tuned.rack_mm / baseline.rack_mm - expected).abs() < 1e-5);
        let (terrain, mut gravel, axles) = setup(0.0);
        let mut settings = CarSetup::default();
        settings.tires = Tires::Snow;
        let mut snow = gravel.with_setup(settings);
        let brake = Controls {
            brake: 1.0,
            ..Controls::default()
        };
        for car in [&mut gravel, &mut snow] {
            car.set_rolling_velocity(Vec2::Y * 22.0, axles);
            run(car, brake, &terrain, axles, 45);
        }
        assert!(snow.velocity.length() > gravel.velocity.length() + 0.5);
    }

    #[test]
    fn render_pose_advances_between_ticks_and_crosses_the_angle_wrap() {
        let (_, spawn, axles) = setup(0.0);
        let mut previous = Car {
            heading: 350.0_f32.to_radians(),
            ..spawn
        };
        previous.wheels[0].spin = 350.0_f32.to_radians();
        previous.wheels[2].spin = 10.0_f32.to_radians();
        previous.update_wheel_poses(axles);
        let mut current = Car {
            position: previous.position + Vec3::Z * (50.0 * STEP),
            heading: 10.0_f32.to_radians(),
            ..previous
        };
        current.wheels[0].spin = 10.0_f32.to_radians();
        current.wheels[2].spin = 350.0_f32.to_radians();
        current.wheels[1].travel = 0.060;
        current.update_wheel_poses(axles);
        let half = previous.interpolate_for_render(current, 0.5);
        assert!((half.position.z - 50.0 / 240.0).abs() < 1e-6);
        assert!(half.forward().abs_diff_eq(Vec2::Y, 1e-5));
        for i in [0, 2] {
            assert!(
                half.wheel_poses[i]
                    .rotation
                    .dot(spawn.wheel_poses[i].rotation)
                    .abs()
                    > 1.0 - 1e-5
            );
        }
        assert!(
            half.wheel_poses[1]
                .offset
                .abs_diff_eq(current.wheel_poses[1].offset * 0.5, 1e-6)
        );

        let next = Car {
            position: current.position + Vec3::Z * (50.0 * STEP),
            ..current
        };
        let at_tick = current.interpolate_for_render(next, 0.0);
        assert!((at_tick.position.z - half.position.z - 50.0 / 240.0).abs() < 1e-6);

        let steering = Car {
            steering: 0.2,
            steering_command: 0.3,
            steering_bias: -0.02,
            ..next
        };
        let half = current.interpolate_for_render(steering, 0.5);
        assert_eq!(half.steering, 0.1);
        assert_eq!(half.steering_command, 0.15);
        assert_eq!(half.steering_bias, -0.01);
    }

    #[test]
    fn handbrake_holds_the_start_on_a_slope_then_the_car_drives_and_brakes() {
        let (terrain, mut car, axles) = setup(240.0);
        let start = car.position;
        let mut released = car;
        run(&mut released, Controls::default(), &terrain, axles, 240);
        assert!(released.position.z - start.z > 1.0);
        let parking = Controls {
            handbrake: true,
            ..Controls::default()
        };
        run(&mut car, parking, &terrain, axles, 240);
        assert!(car.position.xz().distance(start.xz()) < 0.08);

        let throttle = Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        run(&mut car, throttle, &terrain, axles, 120);
        assert!(car.velocity.length() > 5.0);
        assert!(
            car.position.z > 2.0 && car.position.y < start.y,
            "{} / {} (pitch {}, travel {:?})",
            car.position,
            start,
            car.pitch,
            car.wheels.map(|wheel| wheel.travel)
        );

        let turn = Controls {
            steer: 1.0,
            ..throttle
        };
        run(&mut car, turn, &terrain, axles, 90);
        assert!(car.heading > 0.3 && car.position.x > 0.5);

        let brake = Controls {
            brake: 1.0,
            ..Default::default()
        };
        let speed = car.velocity.length();
        run(&mut car, brake, &terrain, axles, 120);
        assert!(
            car.velocity.length() < speed - 5.0,
            "braking from {speed:.2} to {:.2} m/s, wheel speeds {:?}",
            car.velocity.length(),
            car.wheels.map(|wheel| wheel.spin_rate)
        );
    }

    #[test]
    fn staged_start_drives_away_on_gravel_without_the_brake_pedal() {
        let (terrain, mut car, axles) = setup(0.0);
        run(&mut car, Controls::default(), &terrain, axles, 120);
        let start = car.position.xz();
        let throttle = Controls {
            accelerate: 1.0,
            ..Controls::default()
        };
        for _ in 0..360 {
            car.powertrain.stage_start(throttle.accelerate);
        }
        assert_eq!(car.position.xz(), start);
        assert!((car.powertrain.engine.rpm() - 4_200.0).abs() < 1.0);
        assert_eq!(car.powertrain.clutch_torque, 0.0);

        let mut coasting = car;
        for _ in 0..240 {
            coasting.powertrain.stage_start(0.0);
        }
        coasting.powertrain.release_start();
        run(&mut coasting, Controls::default(), &terrain, axles, 30);
        assert!(
            (0.05..1.0).contains(&coasting.velocity.y),
            "launch at idle: {} m/s",
            coasting.velocity.y
        );

        car.powertrain.release_start();
        run(&mut car, throttle, &terrain, axles, 1);
        assert!(car.powertrain.clutch > 0.0 && car.powertrain.clutch < 0.04);
        run(&mut car, throttle, &terrain, axles, 120);
        assert!(
            car.velocity.y > 5.0,
            "launch speed: {} m/s",
            car.velocity.length()
        );
    }

    #[test]
    fn scales_traction_and_braking_with_analog_pedal_travel() {
        let (terrain, mut full, axles) = setup(0.0);
        let mut partial = full;
        let throttle = Controls {
            accelerate: 1.0,
            ..Controls::default()
        };
        run(&mut full, throttle, &terrain, axles, 120);
        run(
            &mut partial,
            Controls {
                accelerate: 0.5,
                ..throttle
            },
            &terrain,
            axles,
            120,
        );
        let speed = partial.velocity.length();
        assert!(
            speed > 2.0 && speed < full.velocity.length() * 0.8,
            "half pedal {speed:.2} m/s, full pedal {:.2} m/s",
            full.velocity.length()
        );

        full = partial;
        let brake = Controls {
            brake: 1.0,
            ..Controls::default()
        };
        run(&mut full, brake, &terrain, axles, 24);
        run(
            &mut partial,
            Controls {
                brake: 0.5,
                ..brake
            },
            &terrain,
            axles,
            24,
        );
        assert!(full.velocity.length() < partial.velocity.length());
        assert!(partial.velocity.length() < speed);
    }

    #[test]
    fn brakes_at_speed_on_gravel_without_erasing_the_turn_at_half_pedal() {
        let (terrain, _, base_axles) = setup(0.0);
        for detent in [None, Some(0), Some(5), Some(10)] {
            let (mut start, axles) = suspension_test_spawn(&terrain, base_axles, detent);
            // Keep the final drive used to calibrate this braking test.
            let braking_setup: CarSetup = serde_json::from_str(r#"{"gearing":-7.5}"#).unwrap();
            start.powertrain = Powertrain::new(braking_setup);
            run(&mut start, Controls::default(), &terrain, axles, 120);
            start.set_rolling_velocity(Vec2::Y * (110.0 / 3.6), axles);
            let turn = Controls {
                steer: 0.451, // About 37% rack travel at steady input.
                ..Controls::default()
            };
            let mut car = start;
            run(&mut car, turn, &terrain, axles, 24);
            let before_braking = car;
            let mut coast = before_braking;
            run(&mut coast, turn, &terrain, axles, 60);
            let braking = Controls { brake: 0.5, ..turn };
            let mut peak_front_slip = 0.0_f32;
            let mut high_slip_steps = [0; 2];
            for _ in 0..60 {
                run(&mut car, braking, &terrain, axles, 1);
                for (steps, front) in high_slip_steps
                    .iter_mut()
                    .zip(&car.suspension_contacts[..2])
                {
                    let braking_slip = -front.tire.slip_ratio;
                    peak_front_slip = peak_front_slip.max(braking_slip);
                    *steps = if braking_slip > 0.25 { *steps + 1 } else { 0 };
                    assert!(
                        *steps < 6,
                        "{detent:?}: sustained front slip {braking_slip:.3}"
                    );
                }
            }
            assert!(
                peak_front_slip < 0.5,
                "{detent:?}: peak front slip {peak_front_slip:.3}"
            );
            let turn_angle = before_braking
                .velocity
                .angle_between(car.velocity)
                .abs()
                .to_degrees();
            let extra_deceleration = coast.velocity.length() - car.velocity.length();
            assert!(
                turn_angle > 5.0 && extra_deceleration > 0.7,
                "{turn_angle} / {extra_deceleration}"
            );

            let mut straight = start;
            run(
                &mut straight,
                Controls {
                    brake: 1.0,
                    ..Controls::default()
                },
                &terrain,
                axles,
                120,
            );
            let deceleration = start.velocity.length() - straight.velocity.length();
            assert!(deceleration > 6.0, "{detent:?}: {deceleration}");
        }
    }

    #[test]
    fn exceeds_180_on_flat_gravel() {
        let (terrain, mut car, axles) = setup(0.0);
        car = car.with_setup(CarSetup::SPEED_TEST_SETUP);
        let throttle = Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        run(&mut car, throttle, &terrain, axles, 20 * 120);
        let speed = car.velocity.length() * 3.6;
        println!(
            "Flat gravel after 20 s: {speed:.1} km/h in gear {}",
            car.powertrain.gear()
        );
        assert!(speed >= 180.0, "top speed at 20 seconds: {speed:.1} km/h");
        assert_eq!(car.powertrain.gear(), 6);
    }

    #[test]
    fn reads_each_wheel_surface_on_its_own_side() {
        let (_, mut car, axles) = setup(0.0);
        let terrain = Terrain::new(CollisionMesh {
            vertices: vec![
                [-10.0, 10.0, 0.0],
                [0.0, 10.0, 0.0],
                [10.0, 10.0, 0.0],
                [-10.0, -10.0, 0.0],
                [0.0, -10.0, 0.0],
                [10.0, -10.0, 0.0],
            ],
            surfaces: [
                (13, vec![[1, 2, 4], [2, 5, 4]]),
                (21, vec![[0, 1, 3], [1, 4, 3]]),
            ]
            .into(),
        });
        car.set_rolling_velocity(vec2(0.0, 10.0), axles);
        let obstacles = Obstacles::default();
        let collider = CarCollider::single(Vec::new());
        assert!(car.step(
            Controls::default(),
            &terrain,
            obstacles.at(BillboardBasis::new(Vec3::Z)),
            &collider,
            axles
        ));
        assert_eq!(
            car.tire_contacts.map(|contact| contact.surface),
            [13, 21, 13, 21]
        );
    }

    #[test]
    fn turns_at_speed_and_handbrake_rotates_the_rear() {
        let (terrain, mut car, axles) = setup(0.0);
        car.set_rolling_velocity(vec2(0.0, 20.0), axles);
        let mut slide = car;
        let steer = Controls {
            steer: 0.35,
            ..Default::default()
        };
        run(&mut car, steer, &terrain, axles, 72);
        run(
            &mut slide,
            Controls {
                handbrake: true,
                ..steer
            },
            &terrain,
            axles,
            72,
        );
        assert!(car.position.x > 1.0 && car.heading > 0.20);
        assert!(slip_angle(&slide) > slip_angle(&car) + 0.15);
        assert!(slide.velocity.length() > 15.0 && slide.velocity.length() < car.velocity.length());
        assert!(slide.wheels[2].spin_rate.abs() < 1e-5);
        assert!(slide.wheels[0].spin > 0.0);
        // The inside rear can lift. The loaded rear tyre should still scrub
        // more than either front tyre while the handbrake locks the rear.
        let [fl, fr, rl, rr] = slide.tire_contacts.map(|contact| contact.slip_speed);
        assert!(rl.max(rr) > fl.max(fr), "{fl} / {fr} / {rl} / {rr}");

        let before = slide.angular_speed.y;
        println!(
            "handbrake release: {:.1}° slip",
            slip_angle(&slide).to_degrees()
        );
        let countersteer = Controls {
            steer: -1.0,
            ..Default::default()
        };
        for _ in 0..66 {
            run(&mut slide, countersteer, &terrain, axles, 1);
            if slide.angular_speed.y < 0.2 {
                break;
            }
        }
        assert!(
            slide.angular_speed.y.abs() < before * 0.6,
            "yaw {:.2} to {:.2} rad/s, slip {:.1}°",
            before,
            slide.angular_speed.y,
            slip_angle(&slide).to_degrees()
        );
        assert!(slide.wheels[2].spin > 0.0);

        run(&mut slide, Controls::default(), &terrain, axles, 108);
        let slip = slip_angle(&slide).to_degrees();
        let speed = slide.velocity.length() * 3.6;
        println!("after recovery: {slip:.1}° slip, {speed:.1} km/h");
        assert!(
            slip < 15.0 && speed > 18.0,
            "after recovery: {slip:.1}° slip, {speed:.1} km/h"
        );
    }

    #[test]
    fn a_broadside_slide_sheds_speed_faster_on_grass_than_gravel() {
        let initial = vec2(18.0, 0.6);
        let coast = |surface| {
            let (terrain, mut car, axles) = setup_on_surface(0.0, surface);
            run(&mut car, Controls::default(), &terrain, axles, 120);
            car.set_rolling_velocity(initial, axles);
            run(&mut car, Controls::default(), &terrain, axles, 12);
            println!(
                "Surface {surface}: {:.1} km/h, {:.1}° slip after 0.1 s",
                car.velocity.length() * 3.6,
                slip_angle(&car).to_degrees()
            );
            car
        };
        let gravel = coast(13);
        let grass = coast(21);
        assert!(gravel.velocity.length() < initial.length());
        assert!(grass.velocity.length() + 0.5 < gravel.velocity.length());
        assert!(gravel.velocity.x > 0.0 && grass.velocity.x > 0.0);
    }

    #[test]
    fn holds_a_fast_turn_under_throttle() {
        let (terrain, _, base_axles) = setup(0.0);
        for detent in [None, Some(0), Some(5), Some(10)] {
            let (mut car, axles) = suspension_test_spawn(&terrain, base_axles, detent);
            car.set_rolling_velocity(vec2(0.0, 24.0), axles);
            let turn = Controls {
                accelerate: 1.0,
                steer: 0.155, // About 11% rack travel at steady input.
                ..Default::default()
            };
            run(&mut car, turn, &terrain, axles, 180);
            let slip = slip_angle(&car).to_degrees();
            println!(
                "fast turn: {slip:.1}° slip, {:.2} m lateral displacement",
                car.position.x
            );
            // A partial steering input should still trace a fast turn on line.
            assert!(
                slip < 12.0 && car.position.x > 6.0,
                "fast turn: {slip:.1}° slip, {:.2} m lateral displacement",
                car.position.x
            );
        }
    }

    #[test]
    fn steering_assist_moves_the_position_target_and_preserves_full_lock() {
        let (terrain, initial, axles) = setup(0.0);
        let released = Controls {
            steering_assist: true,
            ..Controls::default()
        };
        for side in [-1.0, 1.0] {
            let mut straight = initial;
            straight.velocity = vec2(0.0, 15.0);
            run(&mut straight, released, &terrain, axles, 40);
            assert!(straight.steering.abs() < 0.01);

            let light_input = Controls {
                steer: side * 0.25,
                ..released
            };
            let mut stock = straight;
            run(
                &mut stock,
                Controls {
                    steering_assist: false,
                    ..light_input
                },
                &terrain,
                axles,
                1,
            );
            straight.steering_road_torque = -side * 500.0;
            run(&mut straight, light_input, &terrain, axles, 1);
            assert_eq!(straight.steering_bias, -side * STEERING_ASSIST_LIMIT);
            assert!((stock.steering - straight.steering) * side > 0.001);
            run(&mut straight, released, &terrain, axles, 84);
            assert!(straight.steering.abs() < 0.08);

            for lateral_speed in [0.7, 5.0] {
                let mut sliding = initial;
                sliding.velocity = vec2(side * lateral_speed, 15.0);
                for wheel in &mut sliding.wheels {
                    wheel.spin_rate = 15.0 / tarmac_hard::RADIUS;
                }
                run(&mut sliding, released, &terrain, axles, 25);
                assert!(
                    sliding.steering * side > 0.006,
                    "side={side}, lateral speed={lateral_speed}, steering={}, road torque={}",
                    sliding.steering,
                    sliding.steering_road_torque,
                );
                let mut free = sliding;
                let mut restrained = sliding;
                run(&mut free, released, &terrain, axles, 8);
                run(
                    &mut restrained,
                    Controls {
                        steer: -side * 0.25,
                        ..released
                    },
                    &terrain,
                    axles,
                    8,
                );
                assert!((free.steering - restrained.steering) * side > 0.01);
                run(
                    &mut sliding,
                    Controls {
                        steer: -side,
                        ..released
                    },
                    &terrain,
                    axles,
                    90,
                );
                assert!((sliding.steering + side * STEERING_LOCK).abs() < 0.001);
                assert_eq!(sliding.steering_bias, 0.0);
                run(&mut sliding, released, &terrain, axles, 84);
                assert!(
                    sliding.steering.abs() < STEERING_ASSIST_LIMIT + 0.01,
                    "release at {}",
                    sliding.velocity.length()
                );
            }
        }
    }

    #[test]
    fn steering_assist_caps_the_offset_and_leaves_room_at_the_stops() {
        for side in [-1.0, 1.0] {
            let road_torque = 500.0 * side;
            assert_eq!(steering_alignment_bias(0.0, 0.0, road_torque), 0.0);
            for target in [-0.4_f32, 0.0, 0.4] {
                let remaining_travel = STEERING_LOCK - target.abs();
                assert_eq!(
                    steering_alignment_bias(target, 30.0, road_torque),
                    side * STEERING_ASSIST_LIMIT.min(remaining_travel)
                );
                assert_eq!(
                    steering_alignment_bias(
                        target,
                        30.0,
                        side * STEERING_ASSIST_FULL_TORQUE_NM / 2.0
                    ),
                    side * (STEERING_ASSIST_LIMIT / 2.0).min(remaining_travel)
                );
            }
            for stop in [-STEERING_LOCK, STEERING_LOCK] {
                assert_eq!(steering_alignment_bias(stop, 30.0, road_torque), 0.0);
            }
        }
    }

    #[test]
    fn speed_slows_steering_and_recentering_without_changing_full_lock() {
        let (terrain, spawn, axles) = setup(0.0);
        let first_step = |speed_kmh: f32, initial, target| {
            let mut car = spawn;
            car.steering = initial;
            car.set_rolling_velocity(Vec2::Y * (speed_kmh / 3.6), axles);
            run(
                &mut car,
                Controls {
                    steer: target,
                    ..Controls::default()
                },
                &terrain,
                axles,
                1,
            );
            (car.steering - initial).abs()
        };
        for (initial, target) in [(0.0, 1.0), (STEERING_LOCK, 0.0), (STEERING_LOCK, -1.0)] {
            let [stationary, slow, medium, fast] =
                [0.0, 20.0, 100.0, 160.0].map(|speed| first_step(speed, initial, target));
            let gap = (STEERING_LOCK
                * steering_input_curve(target, axles.steering.linear_input_share)
                - initial)
                .abs();
            let response_per_step = axles.steering.response_per_s * STEP;
            assert!((stationary / gap - 0.78 * response_per_step).abs() < 1e-5);
            assert_eq!(stationary, slow);
            assert!(slow > medium && medium > fast);
            assert!((fast / gap - 0.37 * response_per_step).abs() < 1e-5);
        }
        assert_eq!(
            steering_input_curve(1.0, axles.steering.linear_input_share),
            1.0
        );
    }

    #[test]
    fn full_steering_turns_the_velocity_on_loose_ground() {
        // Give the rack time to settle at the faster approach speed.
        const TURN_STEPS: usize = 96;
        for surface in [13, 48] {
            let (terrain, mut spawn, axles) = setup_on_surface(0.0, surface);
            run(&mut spawn, Controls::default(), &terrain, axles, 120);
            for speed in [85.0, 110.0] {
                let after = |steer| {
                    let mut car = spawn;
                    car.set_rolling_velocity(Vec2::Y * (speed / 3.6), axles);
                    run(
                        &mut car,
                        Controls {
                            steer,
                            ..Controls::default()
                        },
                        &terrain,
                        axles,
                        TURN_STEPS,
                    );
                    (
                        car.steering,
                        car.velocity.x.atan2(car.velocity.y).to_degrees(),
                    )
                };
                let [partial, full] = [0.417, 1.0].map(after);
                assert!((full.0 - STEERING_LOCK).abs() < 0.001 * STEERING_LOCK);
                assert!(
                    full.1 > 7.0 && full.1 > partial.1 + 0.5,
                    "surface {surface} at {speed} km/h: {partial:?} / {full:?}"
                );
            }
        }
    }

    #[test]
    fn steering_changes_the_angle_of_an_established_slide_under_power() {
        let (terrain, mut spawn, axles) = setup(0.0);
        run(&mut spawn, Controls::default(), &terrain, axles, 120);

        for direction in [-1.0, 1.0] {
            let mut slide = spawn;
            slide.heading = direction * 26.0_f32.to_radians();
            slide.angular_speed.y = direction * 0.12;
            slide.set_rolling_velocity(Vec2::Y * (106.0 / 3.6), axles);
            slide.powertrain.engine.boost = 1.0;

            let drift_angle =
                |car: &Car| -direction * car.velocity.angle_between(car.forward()).to_degrees();
            let after = |steer| {
                let mut car = slide;
                run(
                    &mut car,
                    Controls {
                        steer: direction * steer,
                        accelerate: 1.0,
                        shift: Some(0),
                        ..Controls::default()
                    },
                    &terrain,
                    axles,
                    72,
                );
                drift_angle(&car)
            };
            let initial = drift_angle(&slide);
            let [counter, neutral, partial, full] = [-0.451, 0.0, 0.531, 1.0].map(after);
            assert!(
                counter.abs() < initial - 5.0
                    && counter < neutral
                    && neutral < partial
                    && partial < full
                    && full > neutral + 5.0,
                "{initial:.1}° to {counter:.1}°, {neutral:.1}°, {partial:.1}°, {full:.1}°"
            );
        }
    }

    #[test]
    fn applies_balanced_downforce_perpendicular_to_airflow() {
        let (terrain, mut start, axles) = setup(0.0);
        start.position.y += 2.0;

        let step = |mut car| {
            run(&mut car, Controls::default(), &terrain, axles, 1);
            assert!(
                car.suspension_contacts
                    .iter()
                    .all(|wheel| wheel.tire_load == 0.0)
            );
            car
        };
        let stopped = step(start);
        assert_eq!(stopped.aero_loads, [0.0, 0.0]);
        for (speed, axle_load) in [(150.0 / 3.6, 200.0), (75.0 / 3.6, 50.0)] {
            let moving = step(Car {
                velocity: Vec2::Y * speed,
                ..start
            });
            for load in moving.aero_loads {
                assert!((load - axle_load).abs() < 0.001);
            }
            assert_eq!(moving.velocity, Vec2::Y * speed);
            let extra_force = (moving.vertical_speed - stopped.vertical_speed) * SPRUNG_MASS / STEP;
            assert!((extra_force + 2.0 * axle_load).abs() < 0.003);
            // Equal axle forces still pitch the chassis about its forward-biased centre of mass.
            let midpoint = (axles.axle_z[0] + axles.axle_z[1]) * 0.5;
            let expected_pitch_rate =
                (midpoint - axles.center_of_mass.z) * 2.0 * axle_load / CHASSIS_INERTIA.x * STEP;
            assert!(
                (moving.angular_speed.x - stopped.angular_speed.x - expected_pitch_rate).abs()
                    < 1e-6
            );
        }

        start.pitch = 0.17;
        start.roll = -0.20;
        let still = step(start);
        let airflow = vec3(9.0, -4.0, 32.0);
        let tilted = step(Car {
            velocity: airflow.xz(),
            vertical_speed: airflow.y,
            ..start
        });
        let horizontal_impulse = (tilted.velocity - airflow.xz() - still.velocity) * MASS;
        let vertical_impulse =
            (tilted.vertical_speed - airflow.y - still.vertical_speed) * SPRUNG_MASS;
        let aero_impulse = vec3(horizontal_impulse.x, vertical_impulse, horizontal_impulse.y);
        assert!(aero_impulse.y < 0.0);
        assert!(aero_impulse.dot(airflow.normalize()).abs() < 0.003);
    }

    #[test]
    fn settles_after_an_airborne_drop_without_support_or_traction_in_the_air() {
        let (terrain, mut car, axles) = setup(0.0);
        car.position.y += 0.6;
        let throttle = Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        run(&mut car, throttle, &terrain, axles, 15);
        assert!(car.velocity.length() < 0.001);
        assert!(car.vertical_speed < -1.0);
        assert!(car.wheels.iter().all(|wheel| wheel.travel < -0.04));
        let mut maximum_bump = 0.0_f32;
        let mut minimum_height = car.position.y;
        for _ in 0..360 {
            run(&mut car, Controls::default(), &terrain, axles, 1);
            maximum_bump = maximum_bump.max(car.wheels[0].travel);
            minimum_height = minimum_height.min(car.position.y);
        }
        assert!(
            maximum_bump > 0.07 && maximum_bump <= axles.wheels[0].setup.bump,
            "{maximum_bump}"
        );
        assert!(
            minimum_height > axles.ride_height - 0.22,
            "{minimum_height}"
        );
        assert!(
            (car.position.y - axles.ride_height).abs() < 0.015,
            "{}",
            car.position.y
        );
        assert!(car.vertical_speed.abs() < 0.015);
    }

    #[test]
    fn limits_rebound_after_a_hard_landing() {
        let (terrain, _, base_axles) = setup(0.0);
        for detent in [None, Some(0), Some(5), Some(10)] {
            let (mut car, axles) = suspension_test_spawn(&terrain, base_axles, detent);
            car.position.y += 0.50;
            car.vertical_speed = -4.5;
            car.set_rolling_velocity(Vec2::Y * 32.0, axles);
            let mut rebound: f32 = 0.0;
            let mut peak_stop: f32 = 0.0;
            for _ in 0..120 {
                run(&mut car, Controls::default(), &terrain, axles, 1);
                rebound = rebound.max(car.vertical_speed);
                let stop_load = car
                    .suspension_contacts
                    .iter()
                    .map(|wheel| wheel.stop_force)
                    .sum();
                peak_stop = peak_stop.max(stop_load);
            }
            println!("{detent:?} landing: rebound {rebound:.3}, peak stop {peak_stop:.0}");
            assert!(
                peak_stop < 97_000.0,
                "{detent:?}: bump stop load {peak_stop:.0} N"
            );
            assert!(
                rebound < 2.88,
                "{detent:?}: landing rebound {rebound:.3} m/s"
            );
        }
    }

    #[test]
    fn catches_the_shell_on_either_side_the_roof_and_both_bumpers() {
        let (terrain, spawn, axles) = setup(0.0);
        let collider = CarCollider::single(
            [-2.0, 2.0]
                .into_iter()
                .flat_map(|z| {
                    let a = vec3(-1.0, -0.58, z);
                    let b = vec3(1.0, -0.58, z);
                    let c = vec3(1.0, 0.67, z);
                    let d = vec3(-1.0, 0.67, z);
                    [[a, b, c], [a, c, d]]
                })
                .collect(),
        );
        let world = Obstacles::default();
        let nearby = world.at(BillboardBasis::new(Vec3::Z));
        let right_angle = std::f32::consts::FRAC_PI_2;
        for (pitch, roll) in [
            (0.0, right_angle),
            (0.0, -right_angle),
            (0.0, 2.0 * right_angle),
            (right_angle, 0.0),
            (-right_angle, 0.0),
        ] {
            let mut car = Car {
                pitch,
                roll,
                vertical_speed: -5.0,
                ..spawn
            };
            let clearance = |car: &Car| {
                collider
                    .body_points()
                    .iter()
                    .fold(f32::INFINITY, |min, &point| {
                        min.min(car.position.y + (car.rotation() * point).y)
                    })
            };
            car.position.y += 0.02 - clearance(&car);
            assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
            assert!(car.body_contact.load > 0.0, "pitch {pitch}, roll {roll}");
            assert!(car.impacts.ground.strength > 0.80);
            assert!(clearance(&car) > -0.003, "clearance {}", clearance(&car));
            assert!(car.vertical_speed < 0.5, "rebound {}", car.vertical_speed);
            assert!(
                car.suspension_contacts
                    .iter()
                    .all(|wheel| wheel.tire_load < 0.01)
            );
            if roll > right_angle {
                for _ in 0..240 {
                    assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
                }
                assert!(clearance(&car) > -0.003);
                assert!(car.vertical_speed.abs() < 0.05);
                assert!(car.impacts.ground.strength < 0.80);
                assert!(
                    (car.rotation() * Vec3::Y).y < -0.99,
                    "pitch {} roll {} pos {} load {} omega {}",
                    car.pitch.to_degrees(),
                    car.roll.to_degrees(),
                    car.position,
                    car.body_contact.load,
                    car.angular_speed,
                );
            }
        }
    }

    #[test]
    fn a_buried_wheel_hub_cannot_push_the_car_out_of_the_ground() {
        let (terrain, mut car, axles) = setup(0.0);
        car.position.y = 0.1;
        assert!(
            axles
                .wheels
                .iter()
                .all(|wheel| car.position.y + wheel.hub.y < 0.0)
        );
        run(&mut car, Controls::default(), &terrain, axles, 1);
        assert!(
            car.suspension_contacts
                .iter()
                .all(|wheel| wheel.tire_load == 0.0)
        );
    }

    #[test]
    fn loads_the_front_under_braking_and_the_outside_wheels_when_cornering() {
        let (terrain, mut car, axles) = setup(0.0);
        car = with_original_gearing(car);
        car.set_rolling_velocity(Vec2::Y * 20.0, axles);
        let mut turning = car;
        let mut coasting = car;
        run(&mut coasting, Controls::default(), &terrain, axles, 35);
        run(
            &mut car,
            Controls {
                brake: 1.0,
                ..Default::default()
            },
            &terrain,
            axles,
            35,
        );
        assert!(car.pitch - coasting.pitch > 0.01, "{}", car.pitch);
        assert!(car.wheels[0].travel - coasting.wheels[0].travel > 0.01);
        assert!(coasting.wheels[2].travel - car.wheels[2].travel > 0.01);
        run(
            &mut turning,
            Controls {
                steer: 0.35,
                ..Default::default()
            },
            &terrain,
            axles,
            55,
        );
        assert!(turning.roll > 0.02, "{}", turning.roll);
        for (inside, outside) in [(0, 1), (2, 3)] {
            let travel_diff = turning.wheels[outside].travel - turning.wheels[inside].travel;
            let load_diff = turning.suspension_contacts[outside].tire_load
                - turning.suspension_contacts[inside].tire_load;
            assert!(
                travel_diff > 0.0 && load_diff > 0.0,
                "{travel_diff} m / {load_diff} N"
            );
        }
    }

    #[test]
    #[ignore = "requiert les données de l’installation PC"]
    fn transfers_load_across_drivetrains_and_surfaces() -> crate::Result<()> {
        use super::super::vehicle::Package;

        let game = crate::frontend::default_game().ok_or("Installation PC absente")?;
        let (_, _, mut axles_206) = setup(0.0);
        let stock = CarSetup::default();
        axles_206.apply_suspension_setup(stock, false);
        let mut cars = vec![("206", axles_206, stock, Powertrain::new(stock))];
        for id in ["mini", "stratos"] {
            let package = Package::load(&game, id)?;
            let (geometry, _) = package.model()?;
            let mut axles = geometry.axles;
            let setup = CarSetup::with_tires(package.vehicle.tires);
            axles.apply_suspension_setup(setup, true);
            cars.push((id, axles, setup, package.vehicle.powertrain(setup)));
        }

        // Compare the hard-ground contact with gravel, earth, grass and the mixed shoulder.
        for surface in [0, 13, 26, 22, 48] {
            let (terrain, _, _) = setup_on_surface(0.0, surface);
            let ground = terrain.ground(Vec2::ZERO, 0.0).unwrap();
            for &(id, axles, setup, powertrain) in &cars {
                let mut start =
                    Car::at_start(Vec3::ZERO, 0.0, ground, axles).with_sdk_setup(setup, powertrain);
                run(&mut start, Controls::default(), &terrain, axles, 120);
                let loads = |car: Car| car.suspension_contacts.map(|contact| contact.tire_load);
                let static_load = loads(start);
                start.set_rolling_velocity(Vec2::Y * 18.0, axles);
                let mut braking = start;
                run(
                    &mut braking,
                    Controls {
                        brake: 0.5,
                        ..Controls::default()
                    },
                    &terrain,
                    axles,
                    36,
                );
                let [fl, fr, rl, rr] = loads(braking);
                let scenario = || format!("{id}, surface {surface}");
                assert!(braking.velocity.length() < 17.7, "{}", scenario());
                assert!(fl + fr > static_load[0] + static_load[1], "{}", scenario());
                assert!(rl + rr < static_load[2] + static_load[3], "{}", scenario());

                for steer in [-0.2, 0.2] {
                    let mut cornering = start;
                    run(
                        &mut cornering,
                        Controls {
                            steer,
                            ..Controls::default()
                        },
                        &terrain,
                        axles,
                        36,
                    );
                    let [fl, fr, rl, rr] = loads(cornering);
                    assert!(cornering.velocity.x * steer > 0.1, "{}", scenario());
                    assert!(((fr + rr) - (fl + rl)) * steer > 0.0, "{}", scenario());
                }
            }
        }
        Ok(())
    }

    #[test]
    fn each_wheel_follows_its_own_side_of_a_bump() {
        let (_, mut car, axles) = setup(0.0);
        let rows = [
            (-10.0, 0.0),
            (2.0, 0.0),
            (2.6, 0.10),
            (3.2, 0.0),
            (10.0, 0.0),
        ];
        let vertices = rows
            .into_iter()
            .flat_map(|(z, h)| [[-5.0, -z, 0.0], [0.0, -z, 0.0], [1.0, -z, h], [5.0, -z, h]])
            .collect();
        let mut faces = Vec::new();
        for row in 0..(rows.len() - 1) {
            for col in 0..3 {
                let a = row * 4 + col;
                faces.extend([[a, a + 1, a + 4], [a + 4, a + 1, a + 5]]);
            }
        }
        let terrain = Terrain::new(CollisionMesh {
            vertices,
            surfaces: [(13, faces)].into(),
        });
        car.set_rolling_velocity(Vec2::Y * 8.0, axles);
        run(&mut car, Controls::default(), &terrain, axles, 22);
        let [fl, fr, rl, rr] = car.wheels.map(|wheel| wheel.travel);
        assert!(
            fl > 0.04 && fl - fr > 0.04 && fl - rl > 0.04 && fl - rr > 0.04,
            "{fl} / {fr} / {rl} / {rr}"
        );
    }

    #[test]
    fn controls_rebound_over_sharp_bumps() {
        let (_, _, base_axles) = setup(0.0);
        let rows = [
            (-10.0, 0.0),
            (4.0, 0.0),
            (4.45, 0.14),
            (5.0, 0.0),
            (7.0, 0.0),
            (7.45, 0.14),
            (8.0, 0.0),
            (100.0, 0.0),
        ];
        let faces = (0..rows.len() - 1)
            .flat_map(|row| {
                let a = row * 2;
                [[a, a + 1, a + 2], [a + 2, a + 1, a + 3]]
            })
            .collect();
        let terrain = Terrain::new(CollisionMesh {
            vertices: rows
                .into_iter()
                .flat_map(|(z, height)| [[-5.0, -z, height], [5.0, -z, height]])
                .collect(),
            surfaces: [(13, faces)].into(),
        });
        for (detent, rise_limit) in [
            (None, 0.15),
            (Some(0), 0.15),
            (Some(5), 0.15),
            (Some(10), 0.19),
        ] {
            let (start, axles) = suspension_test_spawn(&terrain, base_axles, detent);
            let mut car = with_original_gearing(start);
            car.set_rolling_velocity(Vec2::Y * 18.0, axles);
            let mut peak_height: f32 = 0.0;
            let mut rebound_speed: f32 = 0.0;
            for _ in 0..160 {
                run(&mut car, Controls::default(), &terrain, axles, 1);
                peak_height = peak_height.max(car.position.y - axles.static_ride_height());
                if car.position.z > 13.0 {
                    rebound_speed = rebound_speed.max(car.vertical_speed);
                }
            }
            // The carcass runs at 29 psi. The lowered setup still has less
            // compression travel at rest and a separate rise limit.
            println!("{detent:?} bumps: rise {peak_height:.3}, rebound {rebound_speed:.3}");
            assert!(
                peak_height < rise_limit,
                "{detent:?}: chassis rose {peak_height:.3} m"
            );
            assert!(
                rebound_speed < 0.48,
                "{detent:?}: post-bump rebound {rebound_speed:.3} m/s"
            );
        }
    }

    #[test]
    fn passes_under_a_structure_stops_at_the_wall_and_can_reverse() {
        let (terrain, car, axles) = setup(0.0);
        let mut car = with_original_gearing(car);
        let triangle = |y, z| [vec3(-3.0, y, z), vec3(3.0, y, z), vec3(0.0, y + 2.0, z)];
        let wall = triangle(0.0, 10.0);
        let overhead = triangle(3.0, 4.0);
        let mut world = Obstacles::default();
        world.insert(wall, None);
        world.insert(overhead, None);
        let obstacles = world.at(BillboardBasis::new(Vec3::Z));
        // Put this sweep fixture near the CG so the stop does not throw the
        // chassis onto its nose. The frontal-contact test covers that moment.
        let nose_tip = vec3(0.0, axles.center_of_mass.y, 2.0);
        let collider = CarCollider::single(vec![[
            vec3(-1.0, 0.65, 1.8),
            vec3(1.0, 0.65, 1.8),
            nose_tip,
        ]]);
        let throttle = Controls {
            accelerate: 1.0,
            ..Default::default()
        };
        car.set_rolling_velocity(vec2(0.0, 52.0), axles);
        let mut closest_nose_z = f32::NEG_INFINITY;
        for _ in 0..120 {
            assert!(car.step(throttle, &terrain, obstacles, &collider, axles));
            assert!(!obstacles.overlaps(&collider, car.pose()));
            closest_nose_z = closest_nose_z.max((car.position + car.rotation() * nose_tip).z);
        }
        let nose = car.position + car.rotation() * nose_tip;
        assert!(
            (9.95..10.001).contains(&closest_nose_z) && nose.z >= 9.70,
            "closest nose {closest_nose_z}, settled nose {}",
            nose.z,
        );
        assert!(car.velocity.y.abs() < 1.0, "{}", car.velocity);

        let reverse = Controls {
            brake: 1.0,
            ..Default::default()
        };
        for _ in 0..150 {
            assert!(car.step(reverse, &terrain, obstacles, &collider, axles));
        }
        assert!(
            car.position.z < 7.0,
            "{} / {} (pitch {}, travel {:?})",
            car.position,
            car.velocity,
            car.pitch,
            car.wheels.map(|wheel| wheel.travel)
        );
    }

    #[test]
    fn frontal_contact_at_the_bumper_pitches_the_car_after_impact() {
        let (terrain, mut car, axles) = setup(0.0);
        let collider = CarCollider::single(vec![[
            vec3(-0.75, -0.34, 2.0),
            vec3(0.75, -0.34, 2.0),
            vec3(0.0, -0.24, 1.95),
        ]]);
        let mut world = Obstacles::default();
        world.insert(
            [
                vec3(-10.0, -2.0, 3.0),
                vec3(10.0, -2.0, 3.0),
                vec3(0.0, 4.0, 3.0),
            ],
            None,
        );
        let nearby = world.at(BillboardBasis::new(Vec3::Z));
        car.set_rolling_velocity(Vec2::Y * 19.0, axles);
        for _ in 0..6 {
            assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
            assert_eq!(car.scenery_hits, 0);
            assert!(car.velocity.y > 18.0);
        }
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(car.scenery_hits > 0);
        assert!(car.impacts.scenery.strength > 5.0);
        assert_eq!(car.impacts.scrape.strength, 0.0);
        assert!(car.angular_speed.x > 0.25, "{}", car.angular_speed);
        let mut peak_pitch = car.pitch;
        let mut peak_load = 0.0_f32;
        for _ in 0..48 {
            assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
            assert!(!nearby.overlaps(&collider, car.pose()));
            peak_pitch = peak_pitch.max(car.pitch);
            peak_load = peak_load.max(car.suspension_contacts[0].tire_load);
        }
        assert!(peak_pitch > 0.04, "{peak_pitch}");
        assert!(peak_load > 4_000.0, "{peak_load}");
        assert!(car.velocity.y.abs() < 0.5, "{}", car.velocity);
    }

    #[test]
    fn a_glancing_wall_contact_keeps_tangential_speed_without_rebound() {
        let (terrain, mut car, axles) = setup(0.0);
        let collider = CarCollider::single(vec![[
            vec3(1.0, -0.35, -1.0),
            vec3(1.0, -0.35, 1.0),
            vec3(0.95, -0.15, 0.0),
        ]]);
        let mut world = Obstacles::default();
        world.insert(
            [
                vec3(1.02, -2.0, -10.0),
                vec3(1.02, -2.0, 10.0),
                vec3(1.02, 4.0, 0.0),
            ],
            None,
        );
        let nearby = world.at(BillboardBasis::new(Vec3::Z));
        car.set_rolling_velocity(vec2(6.0, 25.0), axles);
        assert!(car.step(Controls::default(), &terrain, nearby, &collider, axles));
        assert!(car.scenery_hits > 0);
        assert!(car.impacts.scenery.pan < -0.5 || car.impacts.scrape.pan < -0.5);
        let hit = if car.impacts.scenery.strength > 0.0 {
            car.impacts.scenery
        } else {
            car.impacts.scrape
        };
        let rotation = car.rotation();
        let center = car.position + rotation * axles.center_of_mass;
        let contact_speed_x = car.velocity.x
            + (rotation * car.angular_speed)
                .cross(hit.position - center)
                .x;
        assert!(contact_speed_x.abs() < 0.3, "{contact_speed_x} m/s");
        assert!(car.velocity.y > 23.0, "{}", car.velocity);
        assert!(!nearby.overlaps(&collider, car.pose()));
    }
}
